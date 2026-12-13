#pragma once

namespace MafiaWheel::Game {

struct VehicleTelemetry {
    bool inVehicle = false;
    float speedMetersPerSec = 0.0f;
    float lateralSlipAngleDeg = 0.0f;
    float steerAngleRad = 0.0f;
    float suspensionDeltaFront = 0.0f;
    float engineRpmNormalized = 0.0f;
    int currentGear = 0;
};

struct VehicleControlOverride {
    bool active = false;
    float targetSteerRad = 0.0f;
    float throttle = 0.0f;
    float brake = 0.0f;
    int targetGear = 0;
};

} // namespace MafiaWheel::Game
