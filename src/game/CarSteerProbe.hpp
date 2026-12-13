#pragma once

#include <array>
#include <cstdint>
#include "game/VehiclePhysicsDb.hpp"

namespace MafiaWheel::Game {

struct SteerProbeEntry {
    uintptr_t self = 0;       // rcx passed to steering (car + 0xF8)
    uintptr_t callerRva = 0;  // RVA of call site
    float lastInput = 0.0f;
    float processed = 0.0f;
    float speedKmh = 0.0f;
    uint32_t calls = 0;
    uint64_t lastTick = 0;
};

struct SteerProbeSnapshot {
    bool steerHooked = false;
    bool throttleHooked = false;
    bool brakeHooked = false;
    bool handbrakeHooked = false;
    bool playerInputHooked = false;
    bool directSteerHooked = false;
    bool vibrationHooked = false;

    bool playerActive = false;
    uintptr_t playerVehicleSelf = 0;
    float speedKmh = 0.0f;
    float forwardX = 0.0f;
    float forwardZ = 1.0f;
    float velX = 0.0f;
    float velY = 0.0f;
    float velZ = 0.0f;
    float vForward = 0.0f;
    float vLateral = 0.0f;
    float vVertical = 0.0f;
    float pitchRate = 0.0f;
    float rollRate = 0.0f;
    float yawRate = 0.0f;
    float chassisForwardZ = 0.0f;
    float chassisUpZ = 1.0f;
    float slipAngleRad = 0.0f;
    float steerAngleMaxLo = 0.6f;
    float actualSteerRad = 0.0f;
    int wheelCount = 4;
    bool isMotorcycle = false;
    bool isFrontWheelDrive = false;
    float frontLeftLoad = 0.0f;
    float frontRightLoad = 0.0f;
    float rearLeftLoad = 0.0f;
    float rearRightLoad = 0.0f;
    float frontLeftComp = 0.0f;
    float frontRightComp = 0.0f;
    float rearLeftComp = 0.0f;
    float rearRightComp = 0.0f;
    float frontWheelOmega = 0.0f;
    float frontLeftOmega = 0.0f;
    float frontRightOmega = 0.0f;
    float rearWheelOmega = 0.0f;
    float rearLeftOmega = 0.0f;
    float rearRightOmega = 0.0f;
    float frontWheelRadius = 0.38f;
    float rearWheelRadius = 0.38f;
    float frontLeftRadius = 0.38f;
    float frontRightRadius = 0.38f;
    float frontLeftSlipLat = 0.0f;
    float frontRightSlipLat = 0.0f;
    uint32_t frontSurfaceMat = 0;
    uint32_t frontRightSurfaceMat = 0;
    float frontLeftSurfaceGrip = 1.0f;
    float frontRightSurfaceGrip = 1.0f;
    bool frontLeftOnGround = true;
    bool frontRightOnGround = true;
    bool rearLeftOnGround = true;
    bool rearRightOnGround = true;
    bool frontLeftFlat = false;
    bool frontRightFlat = false;
    float steerDamage = 0.0f;
    float gameRumbleLow = 0.0f;
    float gameRumbleHigh = 0.0f;
    float engineRpmNorm = 0.0f;
    const VehiclePhysicsProfile* profile = nullptr;
    int currentGear = 0;
    bool engineOn = true;
    int motorMaxGears = 3;
    float motorIdleAv = 85.0f;
    float motorAvPeakStart = 150.0f;
    float motorAvPeakEnd = 280.0f;
    float motorAvMid = 400.0f;
    float motorMaxAv = 550.0f;
    float motorTqIdle = 180.0f;
    float motorTqPeak = 240.0f;
    float motorTqMid = 210.0f;
    float motorTqMax = 160.0f;
    float motorMaxTorque = 240.0f;
    float motorTorqueScale = 1.0f;
    float motorEngineBrakeTq = 45.0f;
    float motorClutchMaxTorque = 0.0f;
    float motorInertia = 0.28f;
    float motorFinalDrive = 3.7f;
    float gearRatios[8]{};
    bool manualActive = false;
    bool motorHooksReady = false;
    int simGear = 0;
    float simEngineAv = 0.0f;
    float simRpmNorm = 0.0f;
    float simClutchRatio = 1.0f;
    float simClutchTorqueNm = 0.0f;
    bool simIgnitionOn = true;
    bool simStalled = false;
    bool simCranking = false;
    bool simGrinding = false;
    float simJudder = 0.0f;
    float simGrindIntensity = 0.0f;
    float appliedSteer = 0.0f;
    float appliedThrottle = 0.0f;
    float appliedBrake = 0.0f;

    uint32_t totalCalls = 0;
    std::array<SteerProbeEntry, 6> entries{};
    size_t entryCount = 0;
};

struct TransmissionCommand {
    bool manualActive = false;
    int targetGear = 0;
    float clutchRatio = 1.0f;
    float clutchTorqueNm = 0.0f;
    float engineAv = 85.0f;
    float rpmNorm = 0.0f;
    float judderIntensity = 0.0f;
    float grindIntensity = 0.0f;
    bool ignitionOn = true;
    bool stalled = false;
    bool cranking = false;
    bool grinding = false;
};

class CarSteerProbe {
public:
    static bool Initialize();
    static void Shutdown();
    static SteerProbeSnapshot GetSnapshot();
    static void SetTransmissionCommand(const TransmissionCommand& cmd);
};

} // namespace MafiaWheel::Game
