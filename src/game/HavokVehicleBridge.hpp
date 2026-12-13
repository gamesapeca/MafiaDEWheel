#pragma once

#include <array>
#include <cstdint>

namespace MafiaWheel::Game {

struct ObservedVehicle {
    uintptr_t vehiclePtr = 0;
    uintptr_t driverInputVtable = 0;
    float speedKmh = 0.0f;
    float steerAngleRad = 0.0f;
    float engineRpm = 0.0f;
    int currentGear = 0;
    bool isReversing = false;
    uint64_t lastTick = 0;
};

struct LiveHavokTelemetry {
    bool active = false;
    uintptr_t vehiclePtr = 0;
    float speedKmh = 0.0f;
    float inputSteer = 0.0f;
    float inputThrottle = 0.0f;
    float inputBrake = 0.0f;
    bool inputHandbrake = false;
    float steerAngleRad = 0.0f;
    float engineRpm = 0.0f;
    int currentGear = 0;
    bool isReversing = false;
    uint32_t driverInputCalls = 0;
    uint32_t steeringCalls = 0;
    uint32_t transmissionCalls = 0;
    uint32_t engineCalls = 0;
    std::array<ObservedVehicle, 6> observed{};
    size_t observedCount = 0;
};

class HavokVehicleBridge {
public:
    static bool Initialize();
    static void Shutdown();
    static LiveHavokTelemetry GetTelemetrySnapshot();
};

} // namespace MafiaWheel::Game
