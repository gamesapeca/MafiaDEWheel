#include "HavokVehicleBridge.hpp"
#include "VehicleScanner.hpp"
#include "core/Logger.hpp"

#include <MinHook.h>
#include <atomic>
#include <cstring>
#include <mutex>

namespace MafiaWheel::Game {

namespace {

using HavokCalcFn = void(__fastcall*)(void* self, float dt, void* vehicle, void* input, void* out);

HavokCalcFn g_origDriverInput = nullptr;
HavokCalcFn g_origSteering = nullptr;
HavokCalcFn g_origTransmission = nullptr;
HavokCalcFn g_origEngine = nullptr;

void* g_driverInputTarget = nullptr;
void* g_steeringTarget = nullptr;
void* g_transmissionTarget = nullptr;
void* g_engineTarget = nullptr;

std::mutex g_telemMutex;
LiveHavokTelemetry g_telem{};
uintptr_t g_playerVehiclePtr = 0;
ULONGLONG g_lastVehicleTick = 0;

uintptr_t GetSlotAddr(const char* className, size_t slotIdx) {
    const auto tables = VehicleScanner::GetResolvedSnapshot();
    for (const auto& t : tables) {
        if (t.label == className && t.vtable && slotIdx < t.slots) {
            return *reinterpret_cast<const uintptr_t*>(t.vtable + slotIdx * sizeof(uintptr_t));
        }
    }
    return 0;
}

ObservedVehicle& FindOrAddObserved(uintptr_t vehPtr) {
    const ULONGLONG now = GetTickCount64();
    for (size_t i = 0; i < g_telem.observedCount; ++i) {
        if (g_telem.observed[i].vehiclePtr == vehPtr) {
            g_telem.observed[i].lastTick = now;
            return g_telem.observed[i];
        }
    }
    if (g_telem.observedCount < g_telem.observed.size()) {
        auto& slot = g_telem.observed[g_telem.observedCount++];
        slot = ObservedVehicle{};
        slot.vehiclePtr = vehPtr;
        slot.lastTick = now;
        return slot;
    }
    size_t oldest = 0;
    for (size_t i = 1; i < g_telem.observed.size(); ++i) {
        if (g_telem.observed[i].lastTick < g_telem.observed[oldest].lastTick) {
            oldest = i;
        }
    }
    g_telem.observed[oldest] = ObservedVehicle{};
    g_telem.observed[oldest].vehiclePtr = vehPtr;
    g_telem.observed[oldest].lastTick = now;
    return g_telem.observed[oldest];
}

void __fastcall HookedDriverInput(void* self, float dt, void* vehicle, void* status, void* out) {
    g_origDriverInput(self, dt, vehicle, status, out);

    if (!vehicle || !out) return;
    const uintptr_t vehAddr = reinterpret_cast<uintptr_t>(vehicle);

    const float accel = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(out) + 0x00);
    const float brake = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(out) + 0x04);
    const float steer = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(out) + 0x08);
    const bool handbrake = (*reinterpret_cast<const uint8_t*>(reinterpret_cast<const uint8_t*>(out) + 0x0C) != 0);
    const float speedMps = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(vehicle) + 0xFC);

    std::lock_guard<std::mutex> lock(g_telemMutex);
    g_playerVehiclePtr = vehAddr;
    g_lastVehicleTick = GetTickCount64();
    g_telem.active = true;
    g_telem.vehiclePtr = vehAddr;
    g_telem.speedKmh = speedMps * 3.6f;
    g_telem.inputThrottle = accel;
    g_telem.inputBrake = brake;
    g_telem.inputSteer = steer;
    g_telem.inputHandbrake = handbrake;
    ++g_telem.driverInputCalls;
}

void __fastcall HookedSteering(void* self, float dt, void* vehicle, void* input, void* out) {
    g_origSteering(self, dt, vehicle, input, out);

    if (!vehicle || !out) return;
    const uintptr_t vehAddr = reinterpret_cast<uintptr_t>(vehicle);
    const float mainSteerRad = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(out) + 0x00);
    const float speedMps = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(vehicle) + 0xFC);
    const void* driverInputPtr = *reinterpret_cast<void* const*>(reinterpret_cast<const uint8_t*>(vehicle) + 0x48);
    const uintptr_t driverVtable = driverInputPtr ? *reinterpret_cast<const uintptr_t*>(driverInputPtr) : 0;

    std::lock_guard<std::mutex> lock(g_telemMutex);
    ++g_telem.steeringCalls;
    auto& obs = FindOrAddObserved(vehAddr);
    obs.speedKmh = speedMps * 3.6f;
    obs.steerAngleRad = mainSteerRad;
    obs.driverInputVtable = driverVtable;

    if (vehAddr == g_playerVehiclePtr) {
        g_telem.steerAngleRad = mainSteerRad;
        g_telem.speedKmh = speedMps * 3.6f;
    }
}

void __fastcall HookedTransmission(void* self, float dt, void* vehicle, void* input, void* out) {
    g_origTransmission(self, dt, vehicle, input, out);

    if (!vehicle || !out) return;
    const uintptr_t vehAddr = reinterpret_cast<uintptr_t>(vehicle);
    const float rpm = *reinterpret_cast<const float*>(reinterpret_cast<const uint8_t*>(out) + 0x00);
    const uint8_t gear = *reinterpret_cast<const uint8_t*>(reinterpret_cast<const uint8_t*>(out) + 0x10);
    const bool reversing = (*reinterpret_cast<const uint8_t*>(reinterpret_cast<const uint8_t*>(out) + 0x11) != 0);

    std::lock_guard<std::mutex> lock(g_telemMutex);
    ++g_telem.transmissionCalls;
    auto& obs = FindOrAddObserved(vehAddr);
    obs.engineRpm = rpm;
    obs.currentGear = static_cast<int>(gear);
    obs.isReversing = reversing;

    if (vehAddr == g_playerVehiclePtr) {
        g_telem.engineRpm = rpm;
        g_telem.currentGear = static_cast<int>(gear);
        g_telem.isReversing = reversing;
    }
}

void __fastcall HookedEngine(void* self, float dt, void* vehicle, void* input, void* out) {
    g_origEngine(self, dt, vehicle, input, out);
    std::lock_guard<std::mutex> lock(g_telemMutex);
    ++g_telem.engineCalls;
}

bool InstallSlotHook(const char* label, size_t slot, void* detour, void** orig, void** targetOut) {
    const uintptr_t addr = GetSlotAddr(label, slot);
    if (!addr) {
        Core::Logger::Error("Slot %s[%zu] not found.", label, slot);
        return false;
    }
    *targetOut = reinterpret_cast<void*>(addr);
    if (MH_CreateHook(*targetOut, detour, orig) != MH_OK || MH_EnableHook(*targetOut) != MH_OK) {
        Core::Logger::Error("Failed to hook %s[%zu] at 0x%llX.", label, slot, static_cast<unsigned long long>(addr));
        *targetOut = nullptr;
        return false;
    }
    Core::Logger::Info("Hooked %s[%zu] at 0x%llX.", label, slot, static_cast<unsigned long long>(addr));
    return true;
}

} // namespace

bool HavokVehicleBridge::Initialize() {
    bool ok = true;
    ok &= InstallSlotHook("hknpVehicleDefaultAnalogDriverInput", 4, reinterpret_cast<void*>(&HookedDriverInput),
                          reinterpret_cast<void**>(&g_origDriverInput), &g_driverInputTarget);
    ok &= InstallSlotHook("hknpVehicleDefaultSteering", 4, reinterpret_cast<void*>(&HookedSteering),
                          reinterpret_cast<void**>(&g_origSteering), &g_steeringTarget);
    ok &= InstallSlotHook("hknpVehicleDefaultTransmission", 4, reinterpret_cast<void*>(&HookedTransmission),
                          reinterpret_cast<void**>(&g_origTransmission), &g_transmissionTarget);
    ok &= InstallSlotHook("hknpVehicleDefaultEngine", 4, reinterpret_cast<void*>(&HookedEngine),
                          reinterpret_cast<void**>(&g_origEngine), &g_engineTarget);
    return ok;
}

void HavokVehicleBridge::Shutdown() {
    auto removeHook = [](void*& target) {
        if (target) {
            MH_DisableHook(target);
            MH_RemoveHook(target);
            target = nullptr;
        }
    };
    removeHook(g_driverInputTarget);
    removeHook(g_steeringTarget);
    removeHook(g_transmissionTarget);
    removeHook(g_engineTarget);
}

LiveHavokTelemetry HavokVehicleBridge::GetTelemetrySnapshot() {
    std::lock_guard<std::mutex> lock(g_telemMutex);
    LiveHavokTelemetry copy = g_telem;
    if (GetTickCount64() - g_lastVehicleTick > 500) {
        copy.active = false;
    }
    return copy;
}

} // namespace MafiaWheel::Game
