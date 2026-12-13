#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "config/Config.hpp"
#include "game/CarSteerProbe.hpp"
#include "input/DirectInputWheel.hpp"

namespace MafiaWheel::Sim {

struct TransmissionState {
    int gear = 0;                 // -1 = R, 0 = N, 1..6 (0 while grinding)
    int maxForwardGears = 3;
    float engineAv = 85.0f;       // rad/s (BeamNG outputAV1 / Mafia curRot)
    float rpmNorm = 0.12f;        // 0..1 normalized
    float clutchPedal = 0.0f;     // 0 = released, 1 = pressed
    float clutchRatio = 1.0f;     // 0 = disengaged, 1 = engaged
    float clutchTorqueNm = 0.0f;  // signed Nm transmitted through torsional friction clutch
    float judderIntensity = 0.0f; // near-stall lugging shudder (0..1)
    float grindIntensity = 0.0f;  // gear-grind tactile pulse (0..1)
    bool ignitionOn = true;
    bool stalled = false;
    bool cranking = false;
    bool grinding = false;
    bool active = false;
};

class TransmissionSim {
public:
    void Reset(int initialGear = 0, float idleAv = 85.0f) {
        m_state = TransmissionState{};
        m_state.gear = initialGear;
        m_state.engineAv = idleAv;
        m_state.ignitionOn = true;
        m_engineAv = idleAv;
        m_gearboxInputAv = 0.0f;
        m_clutchAngle = 0.0f;
        m_clutchAngleSmoothed = 0.0f;
        m_lockDampAvSmoothed = 0.0f;
        m_crankPhase = 0.0f;
        m_stallTimer = 0.45f;
        m_stallJoltTimer = 0.0f;
        m_crankHoldTimer = 0.0f;
        m_neutralTimer = 1.0f;
        m_starterBtnTimer = 0.0f;
        m_idleNoisePhase = 0.0f;
        m_idleErrorSmooth = 0.0f;
        m_throttleSmooth = 0.0f;
        m_revLimiterActive = false;
        m_isGrinding = false;
        m_grindTargetGear = 0;
        m_prevRequestedGear = initialGear;
        m_prevHGear = 0;
        m_hShifterActive = false;
        m_prevShiftUp = false;
        m_prevShiftDown = false;
        m_prevIgnitionBtn = false;
        m_prevCarPtr = 0;
        m_wasInterrupted = false;
        m_savedManualGear = initialGear;
    }

    void Update(float dt,
                const Input::WheelInputState& input,
                const Game::SteerProbeSnapshot& car,
                const Config::ModConfig& cfg) {
        dt = std::clamp(dt, 0.0005f, 0.04f);

        const bool isElectricOrNonStall = (car.profile && car.profile->starterShakeCoeff <= 0.01f && car.profile->gearCount <= 2);
        const bool wantsManual = (cfg.useHShifter || cfg.useClutch) && !car.isMotorcycle && !isElectricOrNonStall && car.playerActive;
        m_state.active = wantsManual;
        if (!wantsManual) {
            if (!car.playerActive) {
                if (!m_wasInterrupted && m_prevCarPtr != 0) {
                    m_savedManualGear = m_isGrinding ? m_grindTargetGear : m_state.gear;
                }
                m_wasInterrupted = true;
            } else {
                m_prevCarPtr = 0;
                m_wasInterrupted = false;
                m_savedManualGear = 0;
            }
            m_state.gear = car.currentGear;
            m_state.engineAv = car.motorIdleAv + car.engineRpmNorm * (car.motorMaxAv - car.motorIdleAv);
            m_state.rpmNorm = car.engineRpmNorm;
            m_state.clutchPedal = 0.0f;
            m_state.clutchRatio = 1.0f;
            m_state.clutchTorqueNm = 0.0f;
            m_state.judderIntensity = 0.0f;
            m_state.grindIntensity = 0.0f;
            m_state.ignitionOn = car.engineOn;
            m_state.stalled = false;
            m_state.cranking = false;
            m_state.grinding = false;
            m_prevShiftUp = input.shiftUp;
            m_prevShiftDown = input.shiftDown;
            m_prevIgnitionBtn = input.ignition;
            return;
        }

        // Per-vehicle SI physical parameters read directly from native Mafia: DE motor struct
        const float idleAv = std::clamp(car.motorIdleAv > 20.0f ? (std::max)(car.motorIdleAv, 68.0f) : 72.0f, 65.0f, 160.0f);
        const float maxAv = std::clamp(car.motorMaxAv > idleAv + 100.0f ? car.motorMaxAv : 550.0f, idleAv + 120.0f, 950.0f);
        const float starterMaxAv = idleAv * 0.48f;
        const float maxTorque = std::clamp(car.motorMaxTorque > 40.0f ? car.motorMaxTorque : 240.0f, 80.0f, 950.0f);
        const float engineInertia = std::clamp(car.motorInertia > 0.05f ? car.motorInertia : 0.28f, 0.12f, 0.85f);
        const float finalDrive = std::clamp(std::abs(car.motorFinalDrive) > 0.5f ? std::abs(car.motorFinalDrive) : 3.7f, 2.0f, 6.5f);
        const int maxGears = std::clamp(car.motorMaxGears > 0 ? car.motorMaxGears : 3, 2, 6);
        m_state.maxForwardGears = maxGears;

        // Driven-axle signed angular velocity (rad/s) for gearbox output shaft (FWD uses front axle, RWD uses rear)
        const bool isFwd = car.isFrontWheelDrive;
        const float rawDriveRadius = isFwd ? car.frontWheelRadius : car.rearWheelRadius;
        const float rawDriveOmega = isFwd ? car.frontWheelOmega : car.rearWheelOmega;
        const float driveRadius = (rawDriveRadius > 0.15f && rawDriveRadius < 0.85f) ? rawDriveRadius : 0.36f;
        const float wheelMag = (std::abs(rawDriveOmega) > 0.15f)
            ? std::abs(rawDriveOmega)
            : std::abs(car.vForward) / driveRadius;
        const float wheelDir = (std::abs(car.vForward) > 0.08f) ? ((car.vForward >= 0.0f) ? 1.0f : -1.0f) : 0.0f;
        const float signedWheelOmega = wheelMag * wheelDir;

        const int hGearNow = std::clamp(input.hShifterGear, -1, 6);

        if (car.playerVehicleSelf != m_prevCarPtr) {
            int initGear = (std::abs(car.speedKmh) < 3.0f) ? 0 : std::clamp(car.currentGear, -1, maxGears);
            bool startWithHShifter = false;
            if (cfg.useHShifter && hGearNow != 0) {
                const int targetH = (hGearNow <= maxGears) ? hGearNow : 0;
                const bool revBlocked = (targetH == -1 && car.vForward > 1.8f);
                initGear = revBlocked ? 0 : targetH;
                startWithHShifter = true;
            }
            Reset(initGear, idleAv);
            m_prevCarPtr = car.playerVehicleSelf;
            m_prevHGear = hGearNow;
            m_hShifterActive = startWithHShifter;
            m_prevRequestedGear = startWithHShifter ? ((hGearNow <= maxGears) ? hGearNow : 0) : initGear;
            m_wasInterrupted = false;
            m_state.active = true;
            m_state.maxForwardGears = maxGears;
            m_state.ignitionOn = true;
            m_state.stalled = false;
            if (m_state.gear != 0) {
                m_gearboxInputAv = signedWheelOmega * GetGearRatio(m_state.gear, car) * finalDrive;
                m_engineAv = std::clamp(std::abs(m_gearboxInputAv), idleAv, maxAv * 0.95f);
            } else {
                m_engineAv = idleAv + car.engineRpmNorm * (maxAv - idleAv) * 0.35f;
                m_gearboxInputAv = m_engineAv;
            }
        } else if (m_wasInterrupted) {
            // Resuming player control in the same vehicle after a cutscene / action cam / pause menu:
            // preserve H-shifter or sequential gear state instead of adopting the cutscene's auto-downshifted gear.
            m_wasInterrupted = false;
            if (cfg.useHShifter && (m_hShifterActive || hGearNow != 0)) {
                m_hShifterActive = true;
                const int targetH = (hGearNow <= maxGears) ? hGearNow : 0;
                const bool revBlocked = (targetH == -1 && car.vForward > 1.8f);
                if (!revBlocked) {
                    m_state.gear = targetH;
                    m_isGrinding = false;
                    m_grindTargetGear = 0;
                    m_prevRequestedGear = targetH;
                }
                m_prevHGear = hGearNow;
            } else if (!m_hShifterActive) {
                m_state.gear = (std::abs(car.speedKmh) < 2.0f && car.currentGear == 0)
                    ? 0
                    : std::clamp(m_savedManualGear, -1, maxGears);
                m_prevRequestedGear = m_state.gear;
                m_isGrinding = false;
                m_grindTargetGear = 0;
            }
            if (car.engineOn) {
                m_state.ignitionOn = true;
                m_state.stalled = false;
                m_stallTimer = 0.45f;
            }
            if (m_state.gear != 0) {
                m_gearboxInputAv = signedWheelOmega * GetGearRatio(m_state.gear, car) * finalDrive;
                m_engineAv = std::clamp(std::abs(m_gearboxInputAv), idleAv, maxAv * 0.98f);
            } else {
                m_engineAv = (std::max)(m_engineAv, idleAv);
                m_gearboxInputAv = m_engineAv;
            }
        }

        // 1. Clutch pedal ratio (0 = disengaged, 1 = engaged) with realistic small pedal deadzones
        const bool hasClutchAxis = cfg.useClutch &&
            cfg.axes[static_cast<size_t>(Config::AxisRole::Clutch)].axisIndex >= 0;
        const float clutchPedal = hasClutchAxis ? std::clamp(input.clutch, 0.0f, 1.0f) : 0.0f;
        m_state.clutchPedal = clutchPedal;
        const float clutchRatio = hasClutchAxis
            ? std::clamp(1.0f - (clutchPedal - 0.05f) / 0.83f, 0.0f, 1.0f)
            : 1.0f;
        m_state.clutchRatio = clutchRatio;

        // 2. Hybrid Ignition button (toggle OFF while running; turn ON + crank while off/stalled)
        const bool ignPressed = input.ignition && !m_prevIgnitionBtn;
        m_prevIgnitionBtn = input.ignition;
        if (ignPressed) {
            if (!m_state.stalled && m_state.ignitionOn) {
                m_state.ignitionOn = false;
                m_state.stalled = true;
                m_starterBtnTimer = 0.0f;
                m_crankHoldTimer = 0.0f;
            } else {
                m_state.ignitionOn = true;
                if (m_state.gear == 0 || !hasClutchAxis || clutchPedal >= 0.65f) {
                    m_starterBtnTimer = 1.40f;
                }
            }
        }
        if (m_starterBtnTimer > 0.0f) {
            m_starterBtnTimer = (std::max)(0.0f, m_starterBtnTimer - dt);
        }

        // 3. Seamless H-Shifter + Sequential Paddles gear selection
        int requestedGear = m_isGrinding ? m_grindTargetGear : m_state.gear;
        const int hGear = hGearNow;
        const bool shiftUpEdge = input.shiftUp && !m_prevShiftUp;
        const bool shiftDownEdge = input.shiftDown && !m_prevShiftDown;
        m_prevShiftUp = input.shiftUp;
        m_prevShiftDown = input.shiftDown;

        if (cfg.useHShifter && hGear != m_prevHGear) {
            m_hShifterActive = true;
        }
        m_prevHGear = hGear;

        if (shiftUpEdge || shiftDownEdge) {
            m_hShifterActive = false;
            if (shiftUpEdge) {
                requestedGear = std::clamp(requestedGear + 1, -1, maxGears);
            } else {
                requestedGear = std::clamp(requestedGear - 1, -1, maxGears);
            }
        } else if (cfg.useHShifter && m_hShifterActive) {
            requestedGear = (hGear <= maxGears) ? hGear : 0;
        }

        if (m_state.gear == 0 && !m_isGrinding) {
            m_neutralTimer = (std::min)(m_neutralTimer + dt, 2.0f);
        }

        // 5. BeamNG manualGearbox.lua:196-265 setGearIndex with synchromesh & gear grind
        if (requestedGear != m_prevRequestedGear) {
            m_prevRequestedGear = requestedGear;
            if (requestedGear == 0) {
                m_state.gear = 0;
                m_isGrinding = false;
                m_grindTargetGear = 0;
                m_neutralTimer = 0.0f;
            } else if (requestedGear != m_state.gear) {
                const float reqRatio = GetGearRatio(requestedGear, car);
                const float targetInputAv = signedWheelOmega * reqRatio * finalDrive;
                const float absAvDiff = std::abs(targetInputAv - m_gearboxInputAv);

                const bool isReverseConflict = (requestedGear == -1 && car.vForward > 1.8f);
                const bool isClassicUnsynced = (car.profile && (car.profile->massKg < 750.0f || car.profile->massKg >= 3000.0f)) || (maxGears <= 3);
                const float allowedNonClutchAv = isClassicUnsynced ? 24.0f : 35.0f;
                const float requiredClutchPedal = 0.65f;
                const bool clutchDepressed = (!hasClutchAxis) || ((1.0f - clutchRatio) >= requiredClutchPedal);

                bool shiftOk = true;
                if (isReverseConflict) {
                    // Jamming Reverse while rolling forward grinds even with clutch depressed
                    shiftOk = false;
                } else if (!clutchDepressed && absAvDiff > allowedNonClutchAv) {
                    // Shifting without clutch outside rev-match window grinds
                    shiftOk = false;
                }

                if (shiftOk) {
                    if (cfg.autoHeelToe && requestedGear >= 1 && m_state.gear > requestedGear &&
                        input.brake > 0.12f && clutchDepressed && std::abs(targetInputAv) > m_engineAv + 25.0f) {
                        m_autoBlipTimer = 0.22f;
                        m_autoBlipTargetAv = std::clamp(std::abs(targetInputAv) * 1.05f, idleAv, maxAv * 0.96f);
                    }
                    m_state.gear = requestedGear;
                    m_isGrinding = false;
                    m_grindTargetGear = 0;
                    m_gearboxInputAv = targetInputAv;
                } else {
                    m_state.gear = 0;
                    m_isGrinding = true;
                    m_grindTargetGear = requestedGear;
                }
            }
        } else if (requestedGear != 0 && requestedGear != m_state.gear) {
            // Re-evaluate engagement whenever lever stays held in a target gear (e.g. Reverse held while slowing or pressing clutch)
            const bool isReverseConflict = (requestedGear == -1 && car.vForward > 1.8f);
            const bool clutchDepressed = (!hasClutchAxis) || ((1.0f - clutchRatio) >= 0.65f);
            if (!isReverseConflict && clutchDepressed) {
                const float reqRatio = GetGearRatio(requestedGear, car);
                m_state.gear = requestedGear;
                m_isGrinding = false;
                m_grindTargetGear = 0;
                m_gearboxInputAv = signedWheelOmega * reqRatio * finalDrive;
            }
        }

        // 6. Sub-stepped 1000 Hz BeamNG powertrain integration (frictionClutch + combustionEngine + manualGearbox)
        const float rawThrottle = std::clamp(input.throttle, 0.0f, 1.0f);
        const bool canCrankSafely = (m_state.gear == 0 || !hasClutchAxis || clutchPedal >= 0.65f);
        const bool bumpStartInGear = (m_state.gear != 0 && m_engineAv >= starterMaxAv * 1.10f);
        const bool accelCrank = m_state.stalled && (
            (m_state.gear == 0 && rawThrottle > 0.22f) ||
            (hasClutchAxis && clutchPedal >= 0.65f && rawThrottle > 0.15f));
        if (accelCrank) {
            m_state.ignitionOn = true;
        }
        const bool btnCrank = m_state.stalled && m_state.ignitionOn && (m_starterBtnTimer > 0.0f || input.ignition) && (canCrankSafely || bumpStartInGear);
        const bool wantsCrank = accelCrank || btnCrank;
        if (wantsCrank && m_state.stalled) {
            m_crankHoldTimer += dt;
        } else {
            m_crankHoldTimer = 0.0f;
        }

        // BeamNG frictionClutch.lua:174, 189-194: native clutch capacity (motor+0x8C) with BeamNG inertia floor
        const float beamngFloorLockTq = maxTorque * 1.25f + maxAv * engineInertia;
        const float lockTorque = (car.motorClutchMaxTorque > 20.0f)
            ? (std::max)(car.motorClutchMaxTorque, beamngFloorLockTq)
            : (std::max)(maxTorque * 1.65f, beamngFloorLockTq);
        const float cumInertia = engineInertia * 0.5f;
        const float lockSpring = 640.0f * cumInertia;
        // Critically damped torsional spring for 60 Hz Mafia: DE wheel feedback (prevents +/-lockTorque ringing),
        // while dynamic Coulomb clamp (slipCap) caps torque during partial clutch engagement so hill starts never stall.
        const float lockDamp = 0.95f * std::sqrt(lockSpring * cumInertia);
        const float maxClutchAngle = std::sqrt(lockTorque / lockSpring) + (std::max)(lockTorque / lockSpring - 1.0f, 0.0f);
        constexpr float kClutchFreePlay = 0.035f;
        constexpr float kClutchStiffness = 1.0f;

        // BeamNG combustionEngine.lua:500: per-vehicle mechanical over-rev ceiling (m_RotationsMaxMax)
        const float maxPhysicalAv = (car.profile && car.profile->rpmMaxMax > car.profile->rpmMax * 1.02f)
            ? (std::max)(car.profile->rpmMaxMax * 0.10471976f, maxAv * 1.10f)
            : (maxAv * 1.38f);

        // Native per-vehicle engine braking torque from motor+0x54 (fallback to BeamNG-scaled profile estimate)
        float nativeEngineBrakeTq = car.motorEngineBrakeTq;
        if (nativeEngineBrakeTq <= 0.1f) {
            float fallbackCoef = 0.18f;
            if (car.profile) {
                if (car.profile->starterShakeCoeff <= 0.01f) fallbackCoef = 0.06f;
                else if (car.profile->massKg >= 3000.0f) fallbackCoef = 0.26f;
                else if (car.profile->motorPower >= 140.0f || car.profile->rpmMax >= 4200.0f) fallbackCoef = 0.22f;
                else if (car.profile->massKg < 750.0f) fallbackCoef = 0.15f;
            }
            nativeEngineBrakeTq = maxTorque * fallbackCoef;
        }
        if (car.profile && car.profile->starterShakeCoeff <= 0.01f) {
            nativeEngineBrakeTq = (std::min)(nativeEngineBrakeTq, maxTorque * 0.08f);
        }

        // Per-vehicle throttle/carburetor response rate (rad/s equivalent)
        float throttleRespRate = 35.0f;
        if (car.profile) {
            if (car.profile->starterShakeCoeff <= 0.01f) {
                throttleRespRate = 80.0f;
            } else if (car.profile->massKg >= 3000.0f) {
                throttleRespRate = 24.0f;
            } else if (car.profile->motorPower >= 140.0f || car.profile->rpmMax >= 4200.0f) {
                throttleRespRate = 55.0f;
            }
        }

        // Classic carburetor idle roughness (combustionEngine.lua:620, 714)
        m_idleNoisePhase += dt * 7.3f;
        if (m_idleNoisePhase > 62.831853f) m_idleNoisePhase -= 62.831853f;
        const float rawIdleNoise = (std::sin(m_idleNoisePhase) * 0.55f + std::sin(m_idleNoisePhase * 2.37f) * 0.45f) *
            ((maxGears <= 3) ? 14.0f : 7.0f);
        m_idleErrorSmooth += (rawIdleNoise - m_idleErrorSmooth) * std::clamp(dt * 8.0f, 0.0f, 1.0f);

        constexpr int kSubsteps = 4;
        const float h = dt / static_cast<float>(kSubsteps);
        float avgClutchTorque = 0.0f;
        float grindAvDiff = 0.0f;
        float lastOverload = 0.0f;

        for (int s = 0; s < kSubsteps; ++s) {
            if (m_state.gear != 0) {
                const float gRatio = GetGearRatio(m_state.gear, car);
                m_gearboxInputAv = signedWheelOmega * gRatio * finalDrive;
            }

            // Advance real crankshaft phase for RPM-synchronized lugging pulses
            m_crankPhase += (std::max)(m_engineAv, 0.0f) * h;
            if (m_crankPhase > 628.31853f) m_crankPhase -= 628.31853f;

            // A. BeamNG frictionClutch.lua:83-112 torsional spring + smoothed viscous damping (zero 2nd-gear ringing)
            const float avDiff = m_engineAv - m_gearboxInputAv;
            const float angleLim = maxClutchAngle * clutchRatio + kClutchFreePlay;
            m_clutchAngle = std::clamp(m_clutchAngle + avDiff * h * kClutchStiffness, -angleLim, angleLim);
            m_clutchAngleSmoothed += (m_clutchAngle - m_clutchAngleSmoothed) * std::clamp(h * 140.0f, 0.0f, 1.0f);
            m_lockDampAvSmoothed += (avDiff - m_lockDampAvSmoothed) * std::clamp(h * 120.0f, 0.0f, 1.0f);
            const float absFree = (std::max)(std::abs(m_clutchAngleSmoothed) - kClutchFreePlay, 0.0f);
            const float angleSign = (m_clutchAngleSmoothed >= 0.0f) ? 1.0f : -1.0f;
            const float springTq = (std::min)(1.0f, absFree) * absFree * angleSign * lockSpring;
            const float dampCap = lockTorque * 0.35f;
            const float dampTq = std::clamp(m_lockDampAvSmoothed * lockDamp * clutchRatio, -dampCap, dampCap);
            // Progressive friction disc torque limit: smooth hill-start slip at partial pedal, full lockTorque when engaged
            const float slipCap = lockTorque * std::pow(clutchRatio, 1.35f);
            float torqueDiff = (clutchRatio > 0.001f)
                ? std::clamp(springTq + dampTq, -slipCap, slipCap)
                : 0.0f;

            // B. Neutral virtual mass & continuous grinding (manualGearbox.lua:71-147)
            if (m_state.gear == 0) {
                float grindTorque = 0.0f;
                if (m_isGrinding && m_grindTargetGear != 0) {
                    const float gRatio = GetGearRatio(m_grindTargetGear, car);
                    const float targetAv = signedWheelOmega * gRatio * finalDrive;
                    const float gDiff = targetAv - m_gearboxInputAv;
                    grindAvDiff = std::abs(gDiff);
                    const bool revBlocked = (m_grindTargetGear == -1 && car.vForward > 1.8f);
                    if (!revBlocked && grindAvDiff < 20.0f) {
                        m_state.gear = m_grindTargetGear;
                        m_isGrinding = false;
                        m_grindTargetGear = 0;
                        m_gearboxInputAv = targetAv;
                    } else {
                        const float tScale = std::clamp(1.0f - (grindAvDiff - 1.0f) / 1000.0f, 0.1f, 1.0f);
                        grindTorque = 50.0f * tScale * ((gDiff >= 0.0f) ? 1.0f : -1.0f);
                    }
                }
                if (m_state.gear == 0) {
                    const float oilDrag = (clutchRatio < 0.10f) ? 0.18f : 0.025f;
                    const float nFric = 1.5f * std::clamp(m_gearboxInputAv, -1.0f, 1.0f) + oilDrag * m_gearboxInputAv;
                    const float shaftTq = torqueDiff - nFric + grindTorque;
                    m_gearboxInputAv += shaftTq * (1.0f / 0.045f) * h;
                }
            }

            // C. BeamNG combustionEngine.lua:704-805 engine torque, idle governor, rev limiter & starter
            const bool starterReady = (m_crankHoldTimer >= 0.55f);
            const bool ignitionFiring = m_state.ignitionOn && ((!m_state.stalled) || (starterReady && m_engineAv >= starterMaxAv * 0.72f));
            float idleThrottle = 0.0f;
            if (ignitionFiring && m_engineAv < idleAv * 1.08f) {
                const float idleErr = idleAv - m_engineAv + m_idleErrorSmooth;
                idleThrottle = std::clamp(0.18f + idleErr * 0.032f, 0.0f, 0.42f);
            }
            float blipThrottle = 0.0f;
            if (ignitionFiring && m_autoBlipTimer > 0.0f && clutchRatio < 0.35f && m_engineAv < m_autoBlipTargetAv) {
                const float avNeed = (m_autoBlipTargetAv - m_engineAv) / (std::max)(maxAv * 0.30f, 40.0f);
                blipThrottle = std::clamp(0.35f + avNeed * 0.55f, 0.0f, 0.88f);
            }
            float desiredThrottle = ignitionFiring ? (std::max)({ rawThrottle, idleThrottle, blipThrottle }) : 0.0f;

            if (m_revLimiterActive || m_engineAv > maxAv) {
                m_revLimiterActive = (m_engineAv > maxAv - 32.0f);
                desiredThrottle = 0.0f;
            }
            m_throttleSmooth += (desiredThrottle - m_throttleSmooth) * std::clamp(h * throttleRespRate, 0.0f, 1.0f);

            const float nativeDynoTq = EvaluateNativeTorqueCurve(m_engineAv, idleAv, maxAv, maxTorque, car);
            // BeamNG combustionEngine.lua:43, 778-779: base + dynamic friction compensated on WOT so full native torque reaches the flywheel
            const float baseFriction = maxTorque * 0.035f;
            const float dynFriction = (maxTorque * 0.055f) / maxAv;
            const float runFricComp = baseFriction + dynFriction * std::abs(m_engineAv);
            float combustionTq = ignitionFiring ? ((nativeDynoTq + runFricComp) * m_throttleSmooth) : 0.0f;

            // D. Pure dynamic torque-deficit lugging & stall jolt (zero fixed % threshold: driven by each car's own
            // combustionTq vs clutch load torqueDiff, engineInertia, idleAv & starterMaxAv)
            const float torqueDeficit = torqueDiff - combustionTq;
            const float overload = (m_engineAv < idleAv && torqueDeficit > 0.0f)
                ? std::clamp(torqueDeficit / (maxTorque * 0.30f), 0.0f, 1.0f)
                : 0.0f;
            float buckingWheelPulse = 0.0f;
            if (!m_state.stalled && m_state.gear != 0 && clutchRatio > 0.20f && overload > 0.05f && m_engineAv > 8.0f) {
                const float lugDepth = std::clamp((idleAv - m_engineAv) / (std::max)(idleAv - starterMaxAv * 0.80f, 8.0f), 0.0f, 1.0f);
                const float snapWave = std::sin(m_crankPhase * 0.40f);
                buckingWheelPulse = overload * lugDepth * clutchRatio * maxTorque * ((snapWave >= 0.0f) ? (1.25f * snapWave) : (1.75f * snapWave));
            } else if (m_stallJoltTimer > 0.0f && m_state.gear != 0 && clutchRatio > 0.25f) {
                // Sharp engine-brake compression snap right as the engine dies (pitches nose down / rear up)
                const float joltEnv = std::clamp(m_stallJoltTimer / 0.16f, 0.0f, 1.0f);
                const float dirSign = (car.vForward >= -0.05f) ? 1.0f : -1.0f;
                buckingWheelPulse = -clutchRatio * maxTorque * 1.85f * joltEnv * dirSign;
            }

            avgClutchTorque += (torqueDiff + buckingWheelPulse);
            lastOverload = overload;

            // Exact Mafia: DE (0x1BDDB4B) + BeamNG (combustionEngine.lua:776-779) per-vehicle engine braking + compression drag
            const float avNorm = std::abs(m_engineAv) / maxAv;
            const float ebRpmScale = 0.35f + 1.25f * std::clamp(avNorm, 0.0f, 1.45f);
            const float ebThrottleGate = wantsCrank ? 0.0f : std::clamp(1.0f - 2.2f * m_throttleSmooth, 0.0f, 1.0f);
            const float overRevDrag = (avNorm > 1.0f) ? ((avNorm - 1.0f) * maxTorque * 1.65f) : 0.0f;
            const float decelDynFriction = ((maxTorque * 0.11f) / maxAv) * std::abs(m_engineAv) * ebThrottleGate;
            const float engineBrakeTq = nativeEngineBrakeTq * 1.65f * ebRpmScale * ebThrottleGate + decelDynFriction + overRevDrag;
            const float rawFricMag = baseFriction + dynFriction * std::abs(m_engineAv) + engineBrakeTq;
            const float stableFricMag = (std::min)(rawFricMag, std::abs(m_engineAv) * engineInertia * (0.85f / h));
            const float frictionTq = stableFricMag * ((m_engineAv >= 0.0f) ? 1.0f : -1.0f);

            const float starterTargetAv = starterReady ? (starterMaxAv * 1.45f) : (starterMaxAv * 0.92f);
            const float starterTq = wantsCrank
                ? (maxTorque * 0.42f * std::clamp(1.0f - m_engineAv / starterTargetAv, -0.5f, 1.0f))
                : 0.0f;

            const float netEngineTq = combustionTq - torqueDiff - frictionTq + starterTq;
            m_engineAv += (netEngineTq / engineInertia) * h;
            if (m_engineAv < -20.0f) m_engineAv = -20.0f;
            if (m_engineAv > maxPhysicalAv) m_engineAv = maxPhysicalAv;
        }

        avgClutchTorque /= static_cast<float>(kSubsteps);

        // 7. Natural Stall & Bump-Start / Starter Catch (combustionEngine.lua:445, 488-496)
        if (m_stallJoltTimer > 0.0f) {
            m_stallJoltTimer = (std::max)(0.0f, m_stallJoltTimer - dt);
        }
        if (m_autoBlipTimer > 0.0f) {
            m_autoBlipTimer = (std::max)(0.0f, m_autoBlipTimer - dt);
        }
        if (!m_state.ignitionOn) {
            m_state.stalled = true;
            m_stallTimer = 0.0f;
        } else if (!m_state.stalled) {
            if (m_engineAv < starterMaxAv * 0.80f) {
                m_stallTimer = (std::max)(0.0f, m_stallTimer - dt);
                if (m_stallTimer <= 0.0f) {
                    m_state.stalled = true;
                    m_stallJoltTimer = 0.16f;
                }
            } else {
                m_stallTimer = 0.32f;
            }
        } else {
            if (m_engineAv >= starterMaxAv * 1.10f) {
                m_state.stalled = false;
                m_stallTimer = 0.32f;
                m_stallJoltTimer = 0.0f;
                m_starterBtnTimer = 0.0f;
            }
        }

        float judder = 0.0f;
        if (!m_state.stalled && m_state.gear != 0 && clutchRatio > 0.20f && lastOverload > 0.05f && m_engineAv < idleAv) {
            const float lugDepth = std::clamp((idleAv - m_engineAv) / (std::max)(idleAv - starterMaxAv * 0.80f, 8.0f), 0.0f, 1.0f);
            judder = lastOverload * lugDepth * clutchRatio;
        }

        m_state.engineAv = (std::max)(0.0f, m_engineAv);
        m_state.rpmNorm = std::clamp(m_state.engineAv / maxAv, 0.0f, 1.0f);
        m_state.clutchTorqueNm = (m_state.gear != 0) ? avgClutchTorque : 0.0f;
        m_state.cranking = wantsCrank && m_state.stalled;
        m_state.grinding = m_isGrinding;
        m_state.grindIntensity = m_isGrinding ? std::clamp(0.35f + grindAvDiff / 220.0f, 0.35f, 1.0f) : 0.0f;
        m_state.judderIntensity = m_state.cranking ? 0.35f : judder;
    }

    const TransmissionState& State() const { return m_state; }

private:
    static float EvaluateNativeTorqueCurve(float av, float idleAv, float maxAv, float fallbackMaxTq, const Game::SteerProbeSnapshot& car) {
        const float scale = (car.motorTorqueScale > 0.05f && car.motorTorqueScale < 5.0f) ? car.motorTorqueScale : 1.0f;
        const float tqIdle = car.motorTqIdle * scale;
        const float tqPeak = car.motorTqPeak * scale;
        const float tqMid = car.motorTqMid * scale;
        const float tqMax = car.motorTqMax * scale;
        const float avPkStart = car.motorAvPeakStart;
        const float avPkEnd = car.motorAvPeakEnd;
        const float avMid = car.motorAvMid;

        // Validate Mafia: DE 5-point torque curve (0x1BDD852..0x1BDD966) before interpolating
        if (tqPeak > 10.0f && avPkStart >= idleAv && avPkEnd >= avPkStart && avMid >= avPkEnd && maxAv >= avMid && maxAv > idleAv + 1.0f) {
            const float clampedAv = std::clamp(av, idleAv, maxAv);
            if (clampedAv < avPkStart && (avPkStart - idleAv) > 0.5f) {
                const float t = (clampedAv - idleAv) / (avPkStart - idleAv);
                return tqIdle + (tqPeak - tqIdle) * t;
            }
            if (clampedAv <= avPkEnd) {
                return tqPeak;
            }
            if (clampedAv < avMid && (avMid - avPkEnd) > 0.5f) {
                const float t = (clampedAv - avPkEnd) / (avMid - avPkEnd);
                return tqPeak - (tqPeak - tqMid) * t;
            }
            if ((maxAv - avMid) > 0.5f) {
                const float t = (clampedAv - avMid) / (maxAv - avMid);
                return (std::max)(tqMid - (tqMid - tqMax) * t, tqPeak * 0.25f);
            }
            return (std::max)(tqMid, tqPeak * 0.25f);
        }

        const float rpmFrac = std::clamp(av / maxAv, 0.0f, 1.35f);
        if (rpmFrac < 0.32f) {
            return fallbackMaxTq * (0.82f + 0.18f * (rpmFrac / 0.32f));
        }
        if (rpmFrac > 0.78f) {
            return fallbackMaxTq * std::clamp(1.0f - 0.14f * ((rpmFrac - 0.78f) / 0.22f), 0.75f, 1.0f);
        }
        return fallbackMaxTq;
    }

    static float GetGearRatio(int gear, const Game::SteerProbeSnapshot& car) {
        const int idx = gear + 1; // -1 -> 0 (R), 0 -> 1 (N), 1..6 -> 2..7
        if (idx >= 0 && idx < 8 && std::abs(car.gearRatios[idx]) > 0.05f) {
            return car.gearRatios[idx];
        }
        static constexpr float kFallbackRatios[8] = { -3.10f, 0.0f, 3.20f, 1.95f, 1.35f, 1.00f, 0.82f, 0.68f };
        return kFallbackRatios[std::clamp(idx, 0, 7)];
    }

    TransmissionState m_state{};
    float m_engineAv = 85.0f;
    float m_gearboxInputAv = 0.0f;
    float m_clutchAngle = 0.0f;
    float m_clutchAngleSmoothed = 0.0f;
    float m_lockDampAvSmoothed = 0.0f;
    float m_crankPhase = 0.0f;
    float m_stallTimer = 0.45f;
    float m_stallJoltTimer = 0.0f;
    float m_autoBlipTimer = 0.0f;
    float m_autoBlipTargetAv = 0.0f;
    float m_crankHoldTimer = 0.0f;
    float m_neutralTimer = 1.0f;
    float m_starterBtnTimer = 0.0f;
    float m_idleNoisePhase = 0.0f;
    float m_idleErrorSmooth = 0.0f;
    float m_throttleSmooth = 0.0f;
    bool m_revLimiterActive = false;
    bool m_isGrinding = false;
    int m_grindTargetGear = 0;
    int m_prevRequestedGear = 0;
    int m_prevHGear = 0;
    bool m_hShifterActive = false;
    bool m_prevShiftUp = false;
    bool m_prevShiftDown = false;
    bool m_prevIgnitionBtn = false;
    uintptr_t m_prevCarPtr = 0;
    bool m_wasInterrupted = false;
    int m_savedManualGear = 0;
};

} // namespace MafiaWheel::Sim
