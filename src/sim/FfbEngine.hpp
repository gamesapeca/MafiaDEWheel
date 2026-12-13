#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "config/Config.hpp"
#include "game/CarSteerProbe.hpp"
#include "input/DirectInputWheel.hpp"

namespace MafiaWheel::Sim {

struct ExponentialSmoothingT {
    float st = 0.0f;
    float stPos = 0.0f;
    float stNeg = 0.0f;

    void Reset(float val = 0.0f) {
        st = val;
        stPos = 0.0f;
        stNeg = 0.0f;
    }

    float Step(float sample, float dt, float window, float window2) {
        const float rateScale = 0.0005f / (std::max)(dt, 0.0005f);
        const float w1 = (std::max)(window * rateScale, 2.0f);
        const float w2 = (std::max)(window2 * rateScale, 2.0f);
        const float a = 2.0f / w1;
        const float a2 = 2.0f / w2;

        float samplst2 = sample - ((sample >= st) ? stPos : stNeg);
        if ((samplst2 - st) * (sample - st) < 0.0f) {
            samplst2 = sample;
        }
        st += a * (samplst2 - st);
        const float dif = samplst2 - st;
        const float a2dif = a2 * dif;
        if (dif >= 0.0f) {
            stPos = (std::min)(dif, stPos + a2dif);
            stNeg = (std::min)(0.0f, stNeg + a2dif);
            st += stPos;
        } else {
            stPos = (std::max)(0.0f, stPos + a2dif);
            stNeg = (std::max)(dif, stNeg + a2dif);
            st += stNeg;
        }
        return st;
    }
};

struct OnlineLineFitting {
    float window = 1.0f;
    float scale = 1000.0f;
    float weight = 0.0f;
    float bias = 0.0f;
    float det = 1.0f;
    float r11 = 0.001f;
    float r12 = 0.0f;
    float r22 = 0.001f;
    float v1 = 0.0f;
    float v2 = 0.0f;

    void Reset(float win, float initWeight) {
        window = win;
        const float invScale = 1.0f / scale;
        weight = initWeight;
        bias = 0.0f;
        det = 1.0f;
        r11 = invScale;
        r12 = 0.0f;
        r22 = invScale;
        v1 = initWeight * invScale;
        v2 = 0.0f;
    }

    void UpdateTime(float x, float y, float dt) {
        const float decay = 1.0f - (2.0f * dt) / (window + dt);
        UpdateInternal(x, y, decay);
    }

    void UpdateSample(float x, float y) {
        const float decay = 1.0f - 2.0f / (window + 1.0f);
        UpdateInternal(x, y, decay);
    }

    float GetXForZeroY() const {
        const float s = (weight >= 0.0f) ? 1.0f : -1.0f;
        return s * (-bias) / (std::abs(weight) + 1e-6f);
    }

private:
    void UpdateInternal(float x, float y, float decay) {
        const float r12Sq = r12 * r12;
        if (det * det < 1e-6f * (r11 * r11 + r12Sq) * (r12Sq + r22 * r22)) {
            decay = 0.99998f;
        }
        r11 = decay * r11 + x * x;
        r12 = decay * r12 + x;
        r22 = decay * r22 + 1.0f;
        v1 = decay * v1 + x * y;
        v2 = decay * v2 + y;

        det = r11 * r22 - r12 * r12;
        const float detInv = std::clamp(1.0f / ((std::abs(det) > 1e-12f) ? det : (det >= 0.0f ? 1e-12f : -1e-12f)), -1e12f, 1e12f);
        const float rawBias = (r11 * v2 - r12 * v1) * detInv;
        const float rawWeight = (v1 - rawBias * r12) / (r11 + 1e-6f);
        weight = std::clamp(rawWeight, -50.0f, 50.0f);
        bias = std::clamp((v2 - weight * r12) / (r22 + 1e-6f), -50.0f, 50.0f);
    }
};

class FfbEngine {
public:
    FfbEngine() {
        Reset();
    }

    void NotifyPauseOrInterruption() {
        m_curForceLimit = 0.0f;
        m_ffbSmooth.Reset(0.0f);
        m_hasPrevWheel = false;
    }

    Input::FfbForces Compute(
        float dt,
        const Input::WheelInputState& input,
        const Game::SteerProbeSnapshot& car,
        const Config::ModConfig& cfg) {

        Input::FfbForces out{};
        if (!car.playerActive || car.isMotorcycle || dt <= 0.0001f || dt > 0.10f) {
            NotifyPauseOrInterruption();
            if (!car.playerActive || car.isMotorcycle) {
                Reset();
            }
            return out;
        }

        if (car.playerVehicleSelf != m_lastVehicleSelf) {
            m_lastVehicleSelf = car.playerVehicleSelf;
            Reset();
            m_lastVehicleSelf = car.playerVehicleSelf;
        }

        constexpr float kForceLimitTarget = 1.0f;
        const float limRate = dt * 1.2f;
        m_curForceLimit += (kForceLimitTarget - m_curForceLimit) * (limRate / (1.0f + limRate));

        const float wheelPos = input.steering;
        if (!m_hasPrevWheel) {
            m_prevWheelPos = wheelPos;
            m_prevAbsWheelPos = std::abs(wheelPos);
            m_prevWheelVelR = 0.0f;
            m_hasPrevWheel = true;
        }

        const float wheelDelta = wheelPos - m_prevWheelPos;
        const float wheelVelRaw = wheelDelta / dt;
        const float fvRate = 100.0f * dt;
        m_wheelVelR += (wheelVelRaw - m_wheelVelR) * (fvRate / (1.0f + fvRate));
        const float wheelAcc = (m_wheelVelR - m_prevWheelVelR) / dt;
        m_fdModel.UpdateTime(wheelAcc, m_prevForceAtDriver, dt);
        m_prevWheelVelR = m_wheelVelR;
        m_prevWheelPos = wheelPos;

        const float speedMps = car.speedKmh / 3.6f;
        const float speedAbs = std::abs(speedMps);
        const float speedNorm = std::clamp(car.speedKmh / 100.0f, 0.0f, 1.2f);
        m_travelDist += speedAbs * dt;

        if (car.frontLeftFlat) {
            m_flatWheelPhase += car.frontLeftOmega * dt;
            if (m_flatWheelPhase > 62.831853f) m_flatWheelPhase -= 62.831853f;
        } else if (car.frontRightFlat) {
            m_flatWheelPhase += car.frontRightOmega * dt;
            if (m_flatWheelPhase > 62.831853f) m_flatWheelPhase -= 62.831853f;
        }

        const auto* prof = cfg.useVehiclePhysicsProfile ? car.profile : nullptr;
        const float massKg = prof ? prof->massKg : 1400.0f;
        const float comY = prof ? prof->comY : 0.25f;
        const float effectiveCasterDeg = (prof && prof->kpCaster > 0.01f) ? prof->kpCaster : 6.0f;
        const float effectiveKpiDeg = (prof && std::abs(prof->kpInclination) > 0.01f) ? std::abs(prof->kpInclination) : 2.5f;
        const float casterScale = (prof ? std::clamp(effectiveCasterDeg / 6.0f, 0.50f, 1.45f) : 1.0f) * cfg.casterScale;
        const float kpiScale = prof ? std::clamp(effectiveKpiDeg / 3.0f, 0.0f, 2.0f) : 0.65f;
        const float tyreStiffScale = (prof ? std::clamp(prof->tyreLateralStiffness / 60.0f, 0.70f, 1.45f) : 1.0f) * cfg.tyreStiffnessScale;
        const float gripScale = prof ? std::clamp(prof->gripCoeff, 0.75f, 1.35f) : 1.0f;
        const float rawSpringScale = prof ? std::clamp(prof->frontSpringK / 45000.0f, 0.65f, 1.50f) : 1.0f;
        float suspDampRatio = 1.0f;
        float travelScale = 1.0f;
        float columnInertiaScale = 1.0f;
        if (prof) {
            const float unsprungKg = (std::max)(prof->frontAxleMassKg, 8.0f) + 12.0f;
            const float critSusp = 2.0f * std::sqrt((std::max)(prof->frontSpringK, 5000.0f) * unsprungKg);
            const float avgDamper = 0.5f * (prof->frontDamperBound + prof->frontDamperRebound);
            suspDampRatio = std::clamp(avgDamper / (std::max)(critSusp, 200.0f), 0.55f, 1.50f);
            travelScale = std::clamp(16.0f / (std::max)(prof->frontSpringLengthCm, 6.0f), 0.65f, 1.65f);
            const float axleFactor = 0.5f + 0.5f * std::clamp(prof->frontAxleMassKg / 15.0f, 0.60f, 1.30f);
            const float chassisMassFactor = std::clamp(std::sqrt(massKg / 1400.0f), 0.78f, 1.15f);
            columnInertiaScale = std::clamp(std::sqrt((prof->frontDrumInertia / 0.32f) * axleFactor) * chassisMassFactor, 0.72f, 1.25f);
        }
        const float springScale = std::clamp(rawSpringScale * (0.70f + 0.30f * suspDampRatio) * (0.80f + 0.20f * travelScale), 0.60f, 1.65f) * cfg.suspensionBumpScale;
        const float starterScale = (prof ? std::clamp(prof->starterShakeCoeff, 0.40f, 2.00f) : 1.0f) * cfg.starterDamageGain;
        const float massWeightScale = std::clamp(std::pow(massKg / 1400.0f, 0.25f), 0.84f, 1.22f) * cfg.massFfbScale;
        const float expectedFrontWheelLoadN = (std::max)(1200.0f, massKg * 9.81f * std::clamp(0.50f + comY * 0.22f, 0.38f, 0.68f) * 0.72f);
        if (prof != m_lastProfile) {
            m_lastProfile = prof;
            m_staticFrontLoadN = expectedFrontWheelLoadN;
            m_staticLoadSettleTime = 0.0f;
        }
        if (m_staticFrontLoadN <= 0.0f) {
            m_staticFrontLoadN = expectedFrontWheelLoadN;
        } else {
            m_staticFrontLoadN = std::clamp(m_staticFrontLoadN, expectedFrontWheelLoadN * 0.40f, expectedFrontWheelLoadN * 1.45f);
        }
        const float refFrontLoadN = (std::max)(800.0f, m_staticFrontLoadN);

        if (car.engineOn && !m_prevEngineOn) {
            m_starterTimer = 0.26f;
        }
        m_prevEngineOn = car.engineOn;
        if (m_starterTimer > 0.0f) {
            m_starterTimer = (std::max)(0.0f, m_starterTimer - dt);
        }

        const bool anyFrontGrounded = car.frontLeftOnGround || car.frontRightOnGround;
        const bool bothFrontGrounded = car.frontLeftOnGround && car.frontRightOnGround;
        const bool anyRearGrounded = car.isMotorcycle ? anyFrontGrounded : (car.rearLeftOnGround || car.rearRightOnGround);
        if (!anyFrontGrounded) {
            m_airborneTime += dt;
            m_minAirVertVel = (std::min)(m_minAirVertVel, car.vVertical);
        }

        // 1. Physics-step event detection using velocity residuals (zero physDt^2 jerk noise!)
        const bool physUpdated = (car.speedKmh != m_prevSpeedKmh || car.vForward != m_prevVForward ||
                                  car.vLateral != m_prevVLateral || car.vVertical != m_prevVVertical ||
                                  car.frontLeftComp != m_prevCompL || car.frontRightComp != m_prevCompR ||
                                  car.rearLeftComp != m_prevRearCompL || car.rearRightComp != m_prevRearCompR ||
                                  car.frontLeftLoad != m_prevLoadL || car.frontRightLoad != m_prevLoadR ||
                                  car.yawRate != m_prevYawRate || car.rollRate != m_prevRollRate);

        if (physUpdated) {
            const float physDt = std::clamp(m_physAccumDt, 0.012f, 0.050f);
            const float dvLong = car.vForward - m_prevVForward;
            const float dvLat = car.vLateral - m_prevVLateral;
            const float dvVert = car.vVertical - m_prevVVertical;
            const float dYaw = car.yawRate - m_prevYawRate;
            const float dRoll = car.rollRate - m_prevRollRate;
            const float dPitch = car.pitchRate - m_prevPitchRate;

            if (m_hasPrevPhys) {
                // Velocity residual vs smooth acceleration: ~0 in smooth braking/cornering/cruising, spikes ONLY on real impacts!
                const float resLong = dvLong - m_accelLongSmooth * physDt;
                const float resLat = dvLat - m_accelLatSmooth * physDt;
                const float resVert = dvVert - m_accelVertSmooth * physDt;
                const float resHoriz = std::hypot(resLong, resLat);
                const float angShock = std::hypot(dYaw, std::hypot(dRoll, dPitch));

                // 1a. Real object & wall collision detector (immune to normal driving/braking jitter)
                const bool isBraking = (input.brake > 0.15f);
                float effResLong = resLong;
                if (isBraking) {
                    if (car.vForward >= 0.0f && resLong < 0.0f) {
                        effResLong = (std::min)(0.0f, resLong + 0.35f);
                    } else if (car.vForward < 0.0f && resLong > 0.0f) {
                        effResLong = (std::max)(0.0f, resLong - 0.35f);
                    }
                }
                const float impactMetric = std::hypot(effResLong, resLat);

                if ((impactMetric > 0.36f && speedAbs > 1.0f) || impactMetric > 0.55f || (angShock > 0.85f && resHoriz > 0.25f)) {
                    const float dir = (std::abs(resLat) > 0.14f)
                        ? (resLat >= 0.0f ? -1.0f : 1.0f)
                        : ((std::abs(dRoll) > 0.28f) ? (dRoll >= 0.0f ? 1.0f : -1.0f)
                                                     : ((dYaw >= 0.0f) ? -1.0f : 1.0f));
                    const float strength = std::clamp(0.48f + (impactMetric - 0.35f) * 0.36f + (std::max)(0.0f, angShock - 0.55f) * 0.22f, 0.48f, 1.00f);
                    if (strength > std::abs(m_collisionPulse)) {
                        m_collisionPulse = dir * strength;
                    }
                    m_collisionHeadroomTimer = 0.16f;
                    m_collisionRattle = (std::max)(m_collisionRattle, std::clamp(strength * 0.65f, 0.22f, 0.65f));
                }

                // 1b. Four-wheel jump landing & massive suspension bottom-out shock (deep, smooth-attack explosive thud!)
                const float dCompL = car.frontLeftComp - m_prevCompL;
                const float dCompR = car.frontRightComp - m_prevCompR;
                const float dLoadL = car.frontLeftLoad - m_prevLoadL;
                const float dLoadR = car.frontRightLoad - m_prevLoadR;
                const float dCompAvgNow = 0.5f * (dCompL + dCompR);
                const float dLoadAvgNow = 0.5f * (dLoadL + dLoadR);
                const float avgLoadNow = 0.5f * (car.frontLeftLoad + car.frontRightLoad);
                const float maxCompNow = (std::max)(car.frontLeftComp, car.frontRightComp);
                const float prevMaxComp = (std::max)(m_prevCompL, m_prevCompR);
                const float dRearCompAvg = 0.5f * (std::abs(car.rearLeftComp - m_prevRearCompL) + std::abs(car.rearRightComp - m_prevRearCompR));
                const float compStepAvg = 0.5f * (std::abs(dCompL) + std::abs(dCompR));

                const bool justLandedFront = (!m_prevAnyGrounded && anyFrontGrounded && m_airborneTime > 0.08f);
                const bool bottomOutHit = (speedAbs > 4.0f && maxCompNow >= 0.92f && prevMaxComp < 0.90f &&
                                           (avgLoadNow > refFrontLoadN * 1.65f || dLoadAvgNow > refFrontLoadN * 0.35f));
                const bool massiveHeaveHit = (speedAbs > 4.5f && dCompAvgNow > 0.085f && dLoadAvgNow > refFrontLoadN * 0.48f);
                const bool hugeVerticalDrop = (input.brake < 0.20f && resVert > 0.70f && compStepAvg > 0.07f);
                if (justLandedFront || hugeVerticalDrop || ((bottomOutHit || massiveHeaveHit) && m_landingTimer < 0.14f)) {
                    const float loadRatio = std::clamp((avgLoadNow / refFrontLoadN - 1.15f) * 0.55f, 0.0f, 0.65f);
                    const float impulseRatio = std::clamp((dLoadAvgNow - refFrontLoadN * 0.30f) / (refFrontLoadN * 0.75f), 0.0f, 0.55f);
                    const float shockBase = (justLandedFront || hugeVerticalDrop)
                        ? std::clamp(m_airborneTime * 1.5f + std::abs(m_minAirVertVel) * 0.14f + resVert * 0.22f, 0.58f, 1.0f)
                        : std::clamp(0.42f + loadRatio + impulseRatio * 0.55f, 0.48f, 0.94f);
                    const float asymDir = (std::abs(dCompL - dCompR) > 0.008f) ? ((dCompL > dCompR) ? 1.0f : -1.0f)
                        : ((car.rollRate >= 0.0f) ? 1.0f : -1.0f);
                    m_landingMag = std::clamp(shockBase * (0.78f + 0.22f * springScale), 0.48f, 1.0f);
                    m_landingDir = asymDir;
                    m_landingTimer = 0.26f;
                    m_airborneTime = 0.0f;
                    m_minAirVertVel = 0.0f;
                } else if (anyFrontGrounded && m_airborneTime > 0.0f) {
                    m_airborneTime = 0.0f;
                    m_minAirVertVel = 0.0f;
                }
                if (!m_prevAnyRearGrounded && anyRearGrounded && !justLandedFront && m_landingTimer > 0.02f) {
                    m_landingMag = std::clamp(m_landingMag + 0.20f, 0.0f, 1.0f);
                }

                // 1c. Rollover chaos
                const float rollMag = std::hypot(car.rollRate, car.pitchRate);
                if (rollMag > 1.25f || car.chassisUpZ < 0.45f) {
                    if (std::abs(resVert) > 0.35f || resHoriz > 0.35f || angShock > 0.35f) {
                        const float whipDir = (car.rollRate >= 0.0f) ? 1.0f : -1.0f;
                        const float whip = std::clamp(0.55f + rollMag * 0.16f + angShock * 0.25f, 0.55f, 1.0f);
                        m_rolloverKick = whipDir * whip;
                    }
                    m_rolloverChaos = std::clamp(rollMag * 0.32f + (car.chassisUpZ < 0.45f ? 0.42f : 0.0f), 0.0f, 0.95f);
                } else {
                    m_rolloverChaos *= 0.78f;
                }

                // 1d. BeamNG Digressive Suspension-to-Steering Coupling (feels minor/medium camera bumps AND punchy rails, zero shots!)
                if (speedAbs > 1.2f) {
                    const float dCompDiff = dCompL - dCompR;
                    const float dCompAvg = 0.5f * (dCompL + dCompR);
                    const float dLoadDiff = (dLoadL - dLoadR) / refFrontLoadN;

                    // Continuous slope/curb tilt from actual spring height difference
                    const float compPosDiff = car.frontLeftComp - car.frontRightComp;
                    const float targetSideTilt = 0.15f * std::tanh((compPosDiff * springScale) / 0.14f);
                    m_curbSidePull += (targetSideTilt - m_curbSidePull) * 0.30f;

                    // Digressive curve (analogous to BeamNG beamDamp:100 -> beamDampFast:1000 velocity split):
                    // High 1:1 sensitivity to minor/medium road bumps & 1930s drag-link symmetric heave, smooth tanh ceiling on huge spikes
                    const float rawAsym = (dCompDiff * 3.0f + dLoadDiff * 0.24f) * springScale;
                    const float rawHeave = (dCompAvg * 1.9f) * springScale;
                    const float digAsym = 0.44f * std::tanh(rawAsym / 0.32f);
                    const float digHeave = 0.16f * std::tanh(rawHeave / 0.14f);
                    const float targetBump = digAsym + digHeave;
                    m_curbPulse += (targetBump - m_curbPulse) * 0.55f;

                    // 1e. Cobblestone vs Dirt/Gravel terrain texture (BeamNG groundmodels: COBBLESTONE=0.05 vs DIRT=0.42!)
                    // Keep cobblestone quiet so tram rails stay crystal-clear above the stones; ramp up only on true loose dirt/grass
                    const float avgGrip = 0.5f * (car.frontLeftSurfaceGrip + car.frontRightSurfaceGrip);
                    const float looseSurface = (avgGrip > 0.05f && avgGrip <= 1.25f) ? std::clamp((0.88f - avgGrip) / 0.25f, 0.0f, 1.0f) : 0.0f;
                    const float suspRough = (std::max)(0.0f, compStepAvg - 0.016f) * 8.0f + (std::max)(0.0f, dRearCompAvg - 0.020f) * 3.0f;
                    const float targetRough = std::clamp(suspRough * (0.25f + 0.75f * looseSurface) + looseSurface * 0.85f, 0.0f, 1.0f);
                    m_roadRoughness += (targetRough - m_roadRoughness) * (targetRough > m_roadRoughness ? 0.30f : 0.20f);
                } else {
                    m_roadRoughness *= 0.75f;
                    m_curbSidePull *= 0.75f;
                }
            }

            const float rawAccelLong = std::clamp(dvLong / physDt, -35.0f, 35.0f);
            const float rawAccelLat = std::clamp(dvLat / physDt, -35.0f, 35.0f);
            const float rawAccelVert = std::clamp(dvVert / physDt, -40.0f, 40.0f);
            m_accelLongSmooth += (rawAccelLong - m_accelLongSmooth) * 0.25f;
            m_accelLatSmooth += (rawAccelLat - m_accelLatSmooth) * 0.25f;
            m_accelVertSmooth += (rawAccelVert - m_accelVertSmooth) * 0.25f;

            m_prevAnyGrounded = anyFrontGrounded;
            m_prevAnyRearGrounded = anyRearGrounded;
            m_prevSpeedKmh = car.speedKmh;
            m_prevSpeedMps = speedMps;
            m_prevVForward = car.vForward;
            m_prevVLateral = car.vLateral;
            m_prevVVertical = car.vVertical;
            m_prevCompL = car.frontLeftComp;
            m_prevCompR = car.frontRightComp;
            m_prevRearCompL = car.rearLeftComp;
            m_prevRearCompR = car.rearRightComp;
            m_prevLoadL = car.frontLeftLoad;
            m_prevLoadR = car.frontRightLoad;
            m_prevYawRate = car.yawRate;
            m_prevRollRate = car.rollRate;
            m_prevPitchRate = car.pitchRate;
            m_physAccumDt = 0.0f;
            m_hasPrevPhys = true;
        } else {
            m_physAccumDt += dt;
            m_roadRoughness *= std::exp(-dt * 4.5f);
        }

        m_collisionPulse *= std::exp(-dt * 8.0f);
        m_collisionRattle *= std::exp(-dt * 11.0f);
        m_curbPulse *= std::exp(-dt * 14.5f);
        m_rolloverKick *= std::exp(-dt * 8.5f);
        m_rolloverChaos *= std::exp(-dt * 4.0f);
        if (m_landingTimer > 0.0f) m_landingTimer = (std::max)(0.0f, m_landingTimer - dt);
        if (m_collisionHeadroomTimer > 0.0f) m_collisionHeadroomTimer = (std::max)(0.0f, m_collisionHeadroomTimer - dt);

        // 2. Per-Wheel Independent Ground Contact & DownForce (BeamNG-style unit physics)
        const float targetGroundScale = bothFrontGrounded ? 1.0f : (anyFrontGrounded ? 0.56f : 0.12f);
        m_groundScale += (targetGroundScale - m_groundScale) * std::clamp(dt * (anyFrontGrounded ? 26.0f : 18.0f), 0.0f, 1.0f);

        const float minWheelContactLoadN = (std::max)(60.0f, refFrontLoadN * 0.04f);
        const float wLoadL = (car.frontLeftOnGround && car.frontLeftLoad > minWheelContactLoadN)
            ? std::clamp(car.frontLeftLoad / refFrontLoadN, 0.0f, 1.55f)
            : 0.0f;
        const float wLoadR = (car.frontRightOnGround && car.frontRightLoad > minWheelContactLoadN)
            ? std::clamp(car.frontRightLoad / refFrontLoadN, 0.0f, 1.55f)
            : 0.0f;

        const float loadShift = std::clamp(-m_accelLongSmooth * 0.025f, -0.22f, 0.25f) * cfg.loadSensitivity;
        float frontLoad = std::clamp(1.0f + loadShift, 0.65f, 1.30f);
        const float avgFrontLoad = 0.5f * ((car.frontLeftOnGround ? car.frontLeftLoad : 0.0f) + (car.frontRightOnGround ? car.frontRightLoad : 0.0f));
        if (bothFrontGrounded && car.chassisUpZ > 0.85f && avgFrontLoad > 250.0f &&
            std::abs(m_accelLongSmooth) < 1.2f && std::abs(m_accelLatSmooth) < 1.2f && std::abs(m_accelVertSmooth) < 1.0f &&
            input.brake < 0.10f) {
            const float targetStaticLoad = std::clamp(avgFrontLoad, expectedFrontWheelLoadN * 0.40f, expectedFrontWheelLoadN * 1.45f);
            const float adaptRate = (m_staticLoadSettleTime < 1.0f) ? 4.0f : 0.8f;
            m_staticFrontLoadN += (targetStaticLoad - m_staticFrontLoadN) * std::clamp(dt * adaptRate, 0.0f, 1.0f);
            m_staticLoadSettleTime = (std::min)(1.0f, m_staticLoadSettleTime + dt);
        }
        const float liveRefFrontLoadN = (std::max)(800.0f, m_staticFrontLoadN);
        if (avgFrontLoad > 50.0f) {
            if (m_frontLoadSmooth <= 0.0f) {
                m_frontLoadSmooth = avgFrontLoad;
            } else {
                m_frontLoadSmooth += (avgFrontLoad - m_frontLoadSmooth) * std::clamp(dt * 24.0f, 0.0f, 1.0f);
            }
            const float wheelLoadNorm = std::clamp(m_frontLoadSmooth / liveRefFrontLoadN, 0.25f, 1.40f);
            frontLoad = std::clamp(0.35f * frontLoad + 0.65f * wheelLoadNorm, 0.25f, 1.40f);
        }
        frontLoad *= m_groundScale;

        const float wheelRadius = std::clamp(car.frontWheelRadius, 0.22f, 0.65f);
        const float rearRadius = std::clamp(car.rearWheelRadius, 0.22f, 0.65f);
        const float vWheelFL = std::abs(car.frontLeftOmega) * wheelRadius;
        const float vWheelFR = std::abs(car.frontRightOmega) * wheelRadius;
        const float vWheelFront = 0.5f * (vWheelFL + vWheelFR);
        const float vWheelFrontMax = (std::max)(vWheelFL, vWheelFR);
        const float vWheelRL = std::abs(car.rearLeftOmega) * rearRadius;
        const float vWheelRR = std::abs(car.rearRightOmega) * rearRadius;
        const float vWheelRearMax = (std::max)(vWheelRL, vWheelRR);
        const float vWheelMax = (std::max)(vWheelFrontMax, vWheelRearMax);
        const bool hasWheelOmega = (car.frontWheelOmega > 0.5f || car.rearWheelOmega > 0.5f);

        constexpr float kFfbSpeedFastMps = 5.0f / 3.6f;
        const float speedEff = (std::max)(speedAbs, vWheelFront);
        const float lowspeedScale = 0.10f + 0.90f * std::clamp(speedEff / kFfbSpeedFastMps, 0.0f, 1.0f);

        // 3. Static Tire Scrub Friction (Dahl Elastic Model for Heavy Stationary Steering)
        const float maxSteerRad = std::clamp(car.steerAngleMaxLo, 0.25f, 1.0f);
        const float steerRad = wheelPos * maxSteerRad;
        if (!anyFrontGrounded) {
            m_tirePatchSteerRad = steerRad;
        } else {
            const float stationary = 1.0f - std::clamp(speedEff / 2.2f, 0.0f, 1.0f);
            constexpr float kMaxStaticTwistRad = 0.055f;
            const float rollRelax = std::clamp(dt * (speedEff * 7.5f + 0.35f * (1.0f - stationary)), 0.0f, 1.0f);
            m_tirePatchSteerRad += (steerRad - m_tirePatchSteerRad) * rollRelax;
            const float twist = steerRad - m_tirePatchSteerRad;
            if (std::abs(twist) > kMaxStaticTwistRad) {
                m_tirePatchSteerRad = steerRad - ((twist >= 0.0f) ? kMaxStaticTwistRad : -kMaxStaticTwistRad);
            }
        }
        const float stationaryFactor = 1.0f - std::clamp(speedEff / 2.5f, 0.0f, 1.0f);
        const float scrubTwist = steerRad - m_tirePatchSteerRad;
        const float staticScrubTorque = -scrubTwist * 13.5f * stationaryFactor * frontLoad * massWeightScale;

        // 4. Forward vs. Reverse Caster Polarity & TRUE Counter-Steer Direction
        // Verified empirically from 105629.csv: wheelPos > 0 = LEFT, while vLateral > 0 (slipAngleRad > 0) = RIGHT!
        // Opposite sign conventions mean true front-tire slip in wheelPos frame is (steerRad + slipContrib)!
        const float forwardDir = std::clamp(car.vForward / 1.8f, -1.0f, 1.0f);
        const float clampedSlip = std::clamp(car.slipAngleRad, -0.95f, 0.95f);
        m_slipSmooth += (clampedSlip - m_slipSmooth) * std::clamp(dt * 20.0f, 0.0f, 1.0f);

        const float slipContrib = (car.vForward > 2.2f) ? (m_slipSmooth * 1.15f) : 0.0f;
        const float effectiveSlip = steerRad + slipContrib;
        const float pneuDenom = 0.27f / tyreStiffScale;
        const float satCurve = std::tanh(effectiveSlip / pneuDenom);

        const float nativeFrontSlipAbs = 0.5f * (std::abs(car.frontLeftSlipLat) + std::abs(car.frontRightSlipLat));
        const float peakSlipMetric = (std::max)(std::abs(effectiveSlip), nativeFrontSlipAbs * 0.85f);
        const float understeerStart = 0.44f * gripScale;
        const float understeerFactor = (peakSlipMetric > understeerStart && car.vForward > 5.5f)
            ? std::clamp((peakSlipMetric - understeerStart) / 0.42f, 0.0f, 1.0f)
            : 0.0f;

        // 5. True Vehicle-Specific Traction & Per-Wheel Independent Lockup / Unilateral Brake Pull
        const float spinVelFront = (std::max)(0.0f, vWheelFrontMax - speedAbs);
        const float spinVelRear = (std::max)(0.0f, vWheelRearMax - speedAbs);
        const float spinVelMax = (std::max)(spinVelFront, spinVelRear);
        const float spinPct = (hasWheelOmega && vWheelMax > 1.5f)
            ? (spinVelMax / (std::max)(speedAbs, 1.4f))
            : 0.0f;
        const float targetSpinStrength = (hasWheelOmega && input.throttle > 0.40f && spinVelMax > 1.35f && spinPct > 0.28f)
            ? std::clamp((spinVelMax - 1.25f) / 4.0f, 0.08f, 1.0f) * std::clamp((input.throttle - 0.35f) / 0.50f, 0.30f, 1.0f)
            : 0.0f;
        m_spinSmooth += (targetSpinStrength - m_spinSmooth) * std::clamp(dt * (targetSpinStrength > m_spinSmooth ? 16.0f : 12.0f), 0.0f, 1.0f);
        const bool isFrontSpin = (spinVelFront > spinVelRear + 0.35f);
        const bool isFrontDriven = car.isFrontWheelDrive;
        const bool isWheelspin = !car.isMotorcycle && isFrontDriven && isFrontSpin && (m_spinSmooth > 0.04f);
        const float diffLockAtten = (prof && prof->diffLocked)
            ? 0.35f
            : ((prof && prof->diffViscous > 1.0f) ? std::clamp(1.0f - prof->diffViscous / 100.0f, 0.45f, 1.0f) : 1.0f);

        // Per-wheel grounded lockup: an airborne wheel locks in mid-air (wLoad=0) and NEVER triggers false system lockup!
        float lockL = 0.0f;
        float lockR = 0.0f;
        float brakeSlipVelMax = 0.0f;
        if (input.brake > 0.20f && speedAbs > 1.8f && hasWheelOmega) {
            const float invSpd = 1.0f / (std::max)(speedAbs, 0.8f);
            const float svL = (wLoadL > 0.05f) ? (std::max)(0.0f, speedAbs - vWheelFL) : 0.0f;
            const float svR = (wLoadR > 0.05f) ? (std::max)(0.0f, speedAbs - vWheelFR) : 0.0f;
            const float srL = std::clamp(svL * invSpd, 0.0f, 1.0f);
            const float srR = std::clamp(svR * invSpd, 0.0f, 1.0f);
            if (wLoadL > 0.05f && srL >= 0.22f && svL >= 0.90f) lockL = srL;
            if (wLoadR > 0.05f && srR >= 0.22f && svR >= 0.90f) lockR = srR;
            brakeSlipVelMax = (std::max)(svL, svR);
        }
        const float totalFrontW = wLoadL + wLoadR;
        const float lockWeighted = (totalFrontW > 0.05f) ? ((wLoadL * lockL + wLoadR * lockR) / totalFrontW) : 0.0f;
        const float lockMax = (std::max)(lockL, lockR);
        const float stribeckCurve = (lockMax >= 0.22f) ? std::clamp((brakeSlipVelMax - 1.2f) / 4.5f, 0.0f, 1.0f) : 0.0f;
        const float lockProg = (lockWeighted >= 0.12f) ? std::clamp((lockWeighted - 0.10f) / 0.65f, 0.0f, 1.0f) : 0.0f;
        const float targetLockSeverity = (lockMax >= 0.22f && lockWeighted >= 0.12f)
            ? std::clamp(lockProg * (0.55f + 0.45f * stribeckCurve), 0.06f, 1.0f)
            : 0.0f;
        m_lockSkidSmooth += (targetLockSeverity - m_lockSkidSmooth) * std::clamp(dt * (targetLockSeverity > m_lockSkidSmooth ? 18.0f : 30.0f), 0.0f, 1.0f);
        const bool isBrakeLockup = (m_lockSkidSmooth > 0.04f);

        float pneuGripMult = 1.0f;
        float casterLoadMult = 1.0f;
        if (isWheelspin) {
            pneuGripMult *= (1.0f - 0.46f * m_spinSmooth);
            casterLoadMult *= (1.0f - 0.26f * m_spinSmooth);
        }
        if (isBrakeLockup) {
            pneuGripMult *= (1.0f - 0.84f * m_lockSkidSmooth);
            casterLoadMult *= (1.0f - 0.66f * m_lockSkidSmooth);
        }

        float targetLockPull = 0.0f;
        if (input.brake > 0.18f && speedAbs > 1.8f && !car.isMotorcycle) {
            // Unilateral braking scrub-radius moment: pulls wheel toward whichever grounded front tire is braking harder!
            const float brakeForceL = wLoadL * (1.0f - 0.30f * lockL);
            const float brakeForceR = wLoadR * (1.0f - 0.30f * lockR);
            targetLockPull = std::clamp((brakeForceL - brakeForceR) * 0.14f * input.brake, -0.18f, 0.18f);
        } else if (isWheelspin && !car.isMotorcycle) {
            // Pure native front load asymmetry & wheel speed mismatch torque-steer (FWD only, attenuated by LSD/DiffLock)
            const float loadAsym = (totalFrontW > 0.10f) ? std::clamp((wLoadL - wLoadR) / totalFrontW, -0.40f, 0.40f) : 0.0f;
            const float spinAsym = std::clamp((vWheelFL - vWheelFR) / 4.0f, -0.25f, 0.25f);
            targetLockPull = std::clamp((loadAsym * 0.14f + spinAsym * 0.10f) * m_spinSmooth * diffLockAtten, -0.11f, 0.11f);
        }
        m_lockPullSmooth += (targetLockPull - m_lockPullSmooth) * std::clamp(dt * 12.0f, 0.0f, 1.0f);

        // Flat/popped tire pull (strictly radius-verified, zero false alignment pull!)
        float flatTirePull = 0.0f;
        float flatTireThump = 0.0f;
        if (!car.isMotorcycle && (car.frontLeftFlat || car.frontRightFlat)) {
            const float flatDir = car.frontLeftFlat ? 1.0f : -1.0f; // pulls toward the flat front tire (+ = LEFT, - = RIGHT)
            const float flatSpeed = std::clamp(car.speedKmh / 25.0f, 0.15f, 1.0f);
            flatTirePull = flatDir * 0.24f * flatSpeed * m_groundScale;
            flatTireThump = std::sin(m_flatWheelPhase) * (0.16f * flatSpeed * m_groundScale);
        }

        // 6. Kingpin Aligning Torque: BeamNG-smooth progressive curve with strong, natural counter-steer pull
        const float speedRamp = 0.25f + 0.75f * std::clamp(car.speedKmh / 15.0f, 0.0f, 1.0f);
        const float bikeScale = car.isMotorcycle ? 0.55f : 1.0f;
        const float alignInput = (forwardDir >= 0.0f) ? effectiveSlip : steerRad;

        const float mechTorque = -alignInput * forwardDir * (0.46f * speedRamp + 0.50f * speedNorm) * frontLoad * casterLoadMult * casterScale * massWeightScale * cfg.mechanicalGain * bikeScale;
        // Static/low-speed KPI jacking self-centering torque (lifts chassis proportionally to |kpInclination| & frontLoad)
        const float kpiTorque = -std::sin(steerRad) * 0.12f * kpiScale * frontLoad * massWeightScale * cfg.mechanicalGain * bikeScale;
        const float pneuGrip = (1.0f - 0.52f * understeerFactor) * pneuGripMult;
        const float pneuTorque = -satCurve * (forwardDir >= 0.0f ? 1.0f : -0.45f) * (0.64f * speedRamp) * frontLoad * massWeightScale * pneuGrip * cfg.pneumaticGain * bikeScale;

        const float impactDuck = (m_collisionHeadroomTimer > 0.0f) ? 0.42f : 1.0f;

        // 4.B Loose-surface hydrodynamic drag (BeamNG groundmodels.json fluidDensity/depth: dirt/gravel/grass/mud ONLY!)
        float looseGroundDrag = 0.0f;
        if (anyFrontGrounded && speedAbs > 1.0f && cfg.softGroundDragGain > 0.01f) {
            const float avgGripNow = 0.5f * (car.frontLeftSurfaceGrip + car.frontRightSurfaceGrip);
            if (avgGripNow > 0.05f && avgGripNow < 0.84f) {
                const float looseFactor = std::clamp((0.84f - avgGripNow) / 0.30f, 0.0f, 1.0f);
                looseGroundDrag = -steerRad * looseFactor * speedNorm * 0.14f * cfg.softGroundDragGain * m_groundScale;
            }
        }

        const float rawAlignTorque = ((mechTorque + pneuTorque + m_lockPullSmooth + flatTirePull + looseGroundDrag) * lowspeedScale + kpiTorque + staticScrubTorque) * impactDuck;
        const float preClampLim = 10.0f * m_curForceLimit;
        const float smoothingParam = std::clamp(cfg.ffbSmoothing, 20.0f, 450.0f);
        const float smoothW1 = smoothingParam * 0.65f; // BeamNG-faithful elastic smoothness (hydros.lua uses 0.70)
        const float smoothW2 = (std::max)(5000.0f, (500.0f - smoothingParam) * 100.0f + 5000.0f);
        float forceAtWheel = m_ffbSmooth.Step(std::clamp(rawAlignTorque, -preClampLim, preClampLim), dt, smoothW1, smoothW2);

        const float gForceVelCoef = (std::min)(1.0f, 1.0f / (std::abs(wheelVelRaw) + 1.0f));
        const float latG = std::clamp(m_accelLatSmooth / 9.81f, -1.5f, 1.5f);
        forceAtWheel += gForceVelCoef * latG * 0.14f * cfg.gforceCoef * m_groundScale * impactDuck;

        // 7. HIGH-BANDWIDTH DIRECT TRANSIENT CHANNEL (live asphalt feel, punchy rails/curbs, clear brake skid & full impacts)
        float directTransients = flatTireThump;

        // Surface scale normalized around default 0.40 -> 1.0x so default config feels genuinely strong!
        const float surfScale = std::clamp(cfg.surfaceGain / 0.40f, 0.0f, 3.0f);
        const float colScale = std::clamp(cfg.collisionGain / 0.80f, 0.0f, 2.5f);

        m_chatterPhase += dt * 6.2831853f * (22.0f + speedNorm * 12.0f);
        if (m_chatterPhase > 62.831853f) m_chatterPhase -= 62.831853f;
        // Warm tactile Stribeck rubber scrub (11.3 / 18.7 / 27.9 Hz -> sandy asphalt texture, no high-pitched buzz!)
        const float skidFreqShift = std::clamp(brakeSlipVelMax / 12.0f + spinVelMax / 10.0f, 0.0f, 1.0f);
        m_sandPhaseA += dt * 6.2831853f * (11.3f + skidFreqShift * 2.8f);
        m_sandPhaseB += dt * 6.2831853f * (18.7f + skidFreqShift * 3.4f);
        m_sandPhaseC += dt * 6.2831853f * (27.9f + skidFreqShift * 4.0f);
        if (m_sandPhaseA > 62.831853f) m_sandPhaseA -= 62.831853f;
        if (m_sandPhaseB > 62.831853f) m_sandPhaseB -= 62.831853f;
        if (m_sandPhaseC > 62.831853f) m_sandPhaseC -= 62.831853f;
        const float skidScrub = 0.60f * std::sin(m_sandPhaseA) + 0.28f * std::sin(m_sandPhaseB) + 0.12f * std::sin(m_sandPhaseC);

        // Tire roll phase synced to live front wheel angular velocity
        m_tireRollPhase += (hasWheelOmega ? car.frontWheelOmega : (speedAbs / wheelRadius)) * dt;
        if (m_tireRollPhase > 62.831853f) m_tireRollPhase -= 62.831853f;

        if (anyFrontGrounded && car.speedKmh > 25.0f && !isBrakeLockup && m_collisionHeadroomTimer <= 0.0f) {
            // Subtle speed-scaled tire roll harmonic so smooth asphalt isn't sterile/dead (low ceiling ~0.032)
            const float rollSpd = std::clamp((car.speedKmh - 25.0f) / 85.0f, 0.0f, 1.0f);
            const float rollGrain = 0.72f * std::sin(m_tireRollPhase * 2.0f) + 0.28f * std::sin(m_tireRollPhase * 3.0f);
            directTransients += rollGrain * (0.032f * rollSpd * surfScale);
        }

        if (anyFrontGrounded && car.speedKmh > 45.0f) {
            const float hs = std::clamp((car.speedKmh - 45.0f) / 65.0f, 0.0f, 1.25f);
            directTransients += std::clamp(car.rollRate * 0.060f * hs, -0.14f, 0.14f);
        }

        if (anyFrontGrounded && (speedAbs > 1.2f || (isWheelspin && vWheelMax > 1.2f))) {
            // Subtle cobblestone / dirt texture (cobble stays quiet at ~0.07 so tram rails stand out cleanly; loose dirt up to 0.22)
            if (m_roadRoughness > 0.03f && speedAbs > 1.2f) {
                const float avgGripNow = 0.5f * (car.frontLeftSurfaceGrip + car.frontRightSurfaceGrip);
                const float looseScale = (avgGripNow > 0.05f && avgGripNow < 0.84f) ? 0.22f : 0.08f;
                const float rutL = std::sin(m_travelDist * 4.2f) * 0.55f + std::sin(m_travelDist * 11.3f) * 0.45f;
                const float rutR = std::sin((m_travelDist + 0.85f) * 4.2f) * 0.55f + std::sin((m_travelDist + 0.40f) * 11.3f) * 0.45f;
                const float rutDiff = (rutL - rutR) * 0.5f;
                const float chatter = std::sin(m_chatterPhase) * 0.45f + rutDiff * 0.55f;
                directTransients += chatter * m_roadRoughness * looseScale * springScale * surfScale;
            }
            // Front wheelspin texture: deeper low-freq tire windup & weight-shift thrum (~9..11 Hz + soft 16 Hz, zero harsh crackle)
            if (isWheelspin) {
                const float deepLaunchThrum = 0.78f * std::sin(m_sandPhaseA * 0.78f) + 0.22f * std::sin(m_sandPhaseB * 0.85f);
                directTransients += deepLaunchThrum * (0.065f + 0.085f * m_spinSmooth) * surfScale;
            }
            // Locked brakes (grounded wheel >= 22% slip past peak): light steering + tactile sandy skid
            if (isBrakeLockup) {
                const float skidSpeedFactor = std::clamp(speedAbs / 6.5f, 0.30f, 1.0f);
                const float loadScale = std::clamp(frontLoad, 0.65f, 1.25f);
                const float bAmp = (0.12f + 0.20f * m_lockSkidSmooth) * skidSpeedFactor * loadScale * surfScale;
                directTransients += skidScrub * bAmp;
            } else if (understeerFactor > 0.28f) {
                directTransients += skidScrub * (0.14f * understeerFactor * surfScale);
            }
        }

        // Digressive suspension bumps, road heave & tram rails (6.5/s slew guard -> feels minor bumps & rails cleanly, zero shots!)
        const float targetSurfOut = (m_curbSidePull + m_curbPulse) * surfScale;
        const float maxSurfStep = 6.5f * dt;
        const float surfDelta = targetSurfOut - m_surfOut;
        if (surfDelta > maxSurfStep) m_surfOut += maxSurfStep;
        else if (surfDelta < -maxSurfStep) m_surfOut -= maxSurfStep;
        else m_surfOut = targetSurfOut;
        directTransients += m_surfOut;

        // Jump landing & massive bottom-out thud (fast 22ms soft-rounded attack + deep 7.5 Hz suspension rebound)
        if (m_landingTimer > 0.0f) {
            const float elapsed = 0.26f - m_landingTimer;
            const float smoothAttack = std::clamp(elapsed / 0.022f, 0.0f, 1.0f);
            const float env = (m_landingTimer / 0.26f) * smoothAttack;
            const float rebound = std::sin(elapsed * 6.2831853f * 7.5f);
            directTransients += (m_landingDir * 0.62f + rebound * 0.58f) * m_landingMag * env * colScale;
        }

        // Real object & wall collisions (full authority!)
        if (std::abs(m_collisionPulse) > 0.005f || m_collisionRattle > 0.005f) {
            directTransients += (m_collisionPulse + skidScrub * m_collisionRattle * 0.45f) * colScale;
        }

        // Rollover chaos
        if (std::abs(m_rolloverKick) > 0.01f || m_rolloverChaos > 0.02f) {
            const float chaOsc = std::sin(m_chatterPhase * 0.7f) * 0.65f + std::sin(m_chatterPhase * 1.6f) * 0.35f;
            directTransients += (m_rolloverKick + chaOsc * m_rolloverChaos) * colScale;
        }

        if (m_starterTimer > 0.0f) {
            directTransients += std::sin(m_starterTimer * 6.2831853f * 18.0f) * 0.08f * starterScale * surfScale;
        }
        if (car.manualActive) {
            if (car.simJudder > 0.01f) {
                const float lugFreq = std::clamp(car.simEngineAv * 0.3183099f, 4.0f, 22.0f);
                m_lugPhase += dt * 6.2831853f * lugFreq;
                if (m_lugPhase > 62.831853f) m_lugPhase -= 62.831853f;
                const float lugWave = 0.70f * std::sin(m_lugPhase) + 0.30f * std::sin(m_lugPhase * 0.25f);
                directTransients += lugWave * 0.11f * car.simJudder * surfScale;
            }
            if (car.simGrinding && car.simGrindIntensity > 0.01f) {
                directTransients += std::sin(m_chatterPhase * 1.55f) * 0.11f * car.simGrindIntensity * surfScale;
            }
            if (car.simCranking) {
                directTransients += std::sin(m_chatterPhase * 0.72f) * 0.07f * starterScale * surfScale;
            }
        }

        forceAtWheel += directTransients;

        // 8. BeamNG Hyperbolic Soft Knee Compression at 90% limit
        constexpr float kCompCoef = 0.90f;
        const float absForce = std::abs(forceAtWheel);
        const float pL = kCompCoef * m_curForceLimit;
        if (absForce > pL && m_curForceLimit > 1e-4f) {
            const float maxXpL = absForce - pL;
            const float compressedMag = absForce - (maxXpL * maxXpL) / (maxXpL + m_curForceLimit - pL + 1e-6f);
            forceAtWheel = (forceAtWheel >= 0.0f) ? compressedMag : -compressedMag;
        }

        float forceAtDriver = forceAtWheel;

        // 9. Adaptive Critical Damping
        m_eqModel.UpdateSample(wheelPos, -forceAtWheel);
        const float eqRate = 100.0f * dt;
        m_eqStiffnessSmooth += ((std::max)(m_eqModel.weight, 0.0f) - m_eqStiffnessSmooth) * (eqRate / (1.0f + eqRate));
        const float sK = (std::max)(m_eqStiffnessSmooth, 0.02f);
        const float sM = (std::max)(m_fdModel.weight, 0.002f);
        const float sDisp = m_eqModel.GetXForZeroY() - wheelPos;

        float dCoef = 1.0f;
        if (forceAtDriver * sDisp > 0.0f) {
            const float kxdt2 = sK * sDisp * sDisp * dt * dt;
            const float pA = (std::min)(1.0f, std::sqrt(kxdt2 / (kxdt2 + sM * wheelDelta * wheelDelta + 1e-8f)));
            dCoef = (std::max)(0.0f, 1.0f - pA);
        }

        const float highSpeedDampRelief = (car.speedKmh > 35.0f)
            ? std::clamp(1.0f - ((car.speedKmh - 35.0f) / 65.0f) * 0.72f * (1.0f - (std::min)(1.0f, std::abs(wheelPos) * 4.0f)), 0.25f, 1.0f)
            : 1.0f;
        const float dampGain = std::clamp(cfg.damperGain, 0.0f, 2.0f);
        const float lockDampDrop = isBrakeLockup ? (1.0f - 0.65f * m_lockSkidSmooth) : 1.0f;
        const float dampCoefLimit = 0.40f * dampGain * columnInertiaScale * highSpeedDampRelief * lockDampDrop * (anyFrontGrounded ? 1.0f : 0.20f);
        const float critDamp = (std::min)(dampCoefLimit, 2.0f * std::sqrt(sM * sK) * dampGain * columnInertiaScale * highSpeedDampRelief * lockDampDrop);
        float dampingForce = -dCoef * critDamp * (wheelDelta / dt);
        const float dfRate = dt * 5.0f;
        m_dampForceLim += (std::abs(dampingForce) - m_dampForceLim) * (dfRate / (1.0f + dfRate));
        dampingForce = std::clamp(dampingForce, -m_dampForceLim, m_dampForceLim);
        dampingForce = std::clamp(dampingForce, -0.32f * dampGain, 0.32f * dampGain);
        forceAtDriver += dampingForce;

        // 10. Softlock with rebound damping (FIXED SIGN: pushes OPPOSITE to wheelPos, back toward center!)
        const float softlockGain = std::clamp(cfg.softlockGain, 0.0f, 1.0f);
        const float absWheelPos = std::abs(wheelPos);
        if (softlockGain > 0.01f) {
            constexpr float kSoftlockThresh = 0.09f;
            float lockForce = std::clamp(1.0f + (absWheelPos - 1.0f) / kSoftlockThresh, -1.0f, 1.0f);
            if (lockForce >= 0.0f) {
                const float reboundVel = (std::max)(0.0f, m_prevAbsWheelPos - absWheelPos) / dt;
                const float dampTerm = 0.35f * reboundVel;
                lockForce -= (std::min)(lockForce, dampTerm * dampTerm);
                const float pushBackSign = (wheelPos >= 0.0f) ? -1.0f : 1.0f;
                const float targetLock = pushBackSign * (std::max)(pushBackSign * forceAtDriver, m_curForceLimit * lockForce);
                forceAtDriver = (1.0f - softlockGain) * forceAtDriver + softlockGain * targetLock;
            }
        }
        m_prevAbsWheelPos = absWheelPos;

        forceAtDriver = std::clamp(forceAtDriver, -m_curForceLimit, m_curForceLimit);
        m_prevForceAtDriver = forceAtDriver;

        out.constantForce = forceAtDriver;
        const float hwStationary = 1.0f - std::clamp(speedEff / 2.8f, 0.0f, 1.0f);
        out.damper = cfg.pureConstantForceFfb
            ? 0.0f
            : std::clamp(hwStationary * 0.45f * (0.4f + 0.6f * dampGain) * m_groundScale, 0.0f, 0.65f);
        out.surfaceRumble = 0.0f;
        out.rumbleFreqHz = 28.0f;
        return out;
    }

    void Reset() {
        m_curForceLimit = 0.0f;
        m_ffbSmooth.Reset(0.0f);
        m_fdModel.Reset(1.0f, 0.01f);
        m_eqModel.Reset(5.0f, 0.25f);
        m_eqStiffnessSmooth = 0.25f;
        m_dampForceLim = 0.25f;
        m_prevWheelPos = 0.0f;
        m_prevAbsWheelPos = 0.0f;
        m_wheelVelR = 0.0f;
        m_prevWheelVelR = 0.0f;
        m_prevForceAtDriver = 0.0f;
        m_tirePatchSteerRad = 0.0f;
        m_hasPrevWheel = false;

        m_prevSpeedKmh = 0.0f;
        m_prevSpeedMps = 0.0f;
        m_prevVForward = 0.0f;
        m_prevVLateral = 0.0f;
        m_prevVVertical = 0.0f;
        m_prevCompL = 0.0f;
        m_prevCompR = 0.0f;
        m_prevRearCompL = 0.0f;
        m_prevRearCompR = 0.0f;
        m_prevLoadL = 0.0f;
        m_prevLoadR = 0.0f;
        m_prevYawRate = 0.0f;
        m_prevRollRate = 0.0f;
        m_prevPitchRate = 0.0f;
        m_prevAnyGrounded = true;
        m_prevAnyRearGrounded = true;

        m_slipSmooth = 0.0f;
        m_frontLoadSmooth = 0.0f;
        m_staticFrontLoadN = 0.0f;
        m_staticLoadSettleTime = 0.0f;
        m_lastProfile = nullptr;
        m_groundScale = 1.0f;
        m_accelLongSmooth = 0.0f;
        m_accelLatSmooth = 0.0f;
        m_accelVertSmooth = 0.0f;
        m_lockPullSmooth = 0.0f;
        m_lockSkidSmooth = 0.0f;
        m_spinSmooth = 0.0f;
        m_collisionPulse = 0.0f;
        m_collisionRattle = 0.0f;
        m_collisionHeadroomTimer = 0.0f;
        m_curbPulse = 0.0f;
        m_curbSidePull = 0.0f;
        m_surfOut = 0.0f;
        m_roadRoughness = 0.0f;
        m_landingMag = 0.0f;
        m_landingDir = 1.0f;
        m_landingTimer = 0.0f;
        m_airborneTime = 0.0f;
        m_minAirVertVel = 0.0f;
        m_rolloverKick = 0.0f;
        m_rolloverChaos = 0.0f;
        m_starterTimer = 0.0f;
        m_chatterPhase = 0.0f;
        m_sandPhaseA = 0.0f;
        m_sandPhaseB = 0.0f;
        m_sandPhaseC = 0.0f;
        m_tireRollPhase = 0.0f;
        m_flatWheelPhase = 0.0f;
        m_travelDist = 0.0f;
        m_physAccumDt = 0.0f;
        m_hasPrevPhys = false;
        m_prevEngineOn = false;
    }

private:
    uintptr_t m_lastVehicleSelf = 0;
    float m_curForceLimit = 0.0f;
    ExponentialSmoothingT m_ffbSmooth{};
    OnlineLineFitting m_fdModel{};
    OnlineLineFitting m_eqModel{};
    float m_eqStiffnessSmooth = 0.25f;
    float m_dampForceLim = 0.25f;
    float m_prevWheelPos = 0.0f;
    float m_prevAbsWheelPos = 0.0f;
    float m_wheelVelR = 0.0f;
    float m_prevWheelVelR = 0.0f;
    float m_prevForceAtDriver = 0.0f;
    float m_tirePatchSteerRad = 0.0f;
    bool m_hasPrevWheel = false;

    float m_prevSpeedKmh = 0.0f;
    float m_prevSpeedMps = 0.0f;
    float m_prevVForward = 0.0f;
    float m_prevVLateral = 0.0f;
    float m_prevVVertical = 0.0f;
    float m_prevCompL = 0.0f;
    float m_prevCompR = 0.0f;
    float m_prevRearCompL = 0.0f;
    float m_prevRearCompR = 0.0f;
    float m_prevLoadL = 0.0f;
    float m_prevLoadR = 0.0f;
    float m_prevYawRate = 0.0f;
    float m_prevRollRate = 0.0f;
    float m_prevPitchRate = 0.0f;
    bool m_prevAnyGrounded = true;
    bool m_prevAnyRearGrounded = true;

    float m_slipSmooth = 0.0f;
    float m_frontLoadSmooth = 0.0f;
    float m_staticFrontLoadN = 0.0f;
    float m_staticLoadSettleTime = 0.0f;
    const Game::VehiclePhysicsProfile* m_lastProfile = nullptr;
    float m_groundScale = 1.0f;
    float m_accelLongSmooth = 0.0f;
    float m_accelLatSmooth = 0.0f;
    float m_accelVertSmooth = 0.0f;
    float m_lockPullSmooth = 0.0f;
    float m_lockSkidSmooth = 0.0f;
    float m_spinSmooth = 0.0f;
    float m_collisionPulse = 0.0f;
    float m_collisionRattle = 0.0f;
    float m_collisionHeadroomTimer = 0.0f;
    float m_curbPulse = 0.0f;
    float m_curbSidePull = 0.0f;
    float m_surfOut = 0.0f;
    float m_roadRoughness = 0.0f;
    float m_landingMag = 0.0f;
    float m_landingDir = 1.0f;
    float m_landingTimer = 0.0f;
    float m_airborneTime = 0.0f;
    float m_minAirVertVel = 0.0f;
    float m_rolloverKick = 0.0f;
    float m_rolloverChaos = 0.0f;
    float m_starterTimer = 0.0f;
    float m_chatterPhase = 0.0f;
    float m_lugPhase = 0.0f;
    float m_sandPhaseA = 0.0f;
    float m_sandPhaseB = 0.0f;
    float m_sandPhaseC = 0.0f;
    float m_tireRollPhase = 0.0f;
    float m_flatWheelPhase = 0.0f;
    float m_travelDist = 0.0f;
    float m_physAccumDt = 0.0f;
    bool m_hasPrevPhys = false;
    bool m_prevEngineOn = false;
};

} // namespace MafiaWheel::Sim
