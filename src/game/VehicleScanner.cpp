#include "VehicleScanner.hpp"
#include "RttiScanner.hpp"
#include "core/Logger.hpp"

#include <mutex>

namespace MafiaWheel::Game {

namespace {

std::mutex g_scanMutex;
std::vector<ResolvedVTable> g_tables;

void Resolve(const char* label, const char* rttiName) {
    ResolvedVTable entry{};
    entry.label = label;
    entry.rttiName = rttiName;
    entry.vtable = RttiScanner::FindVTable(rttiName);
    entry.slots = RttiScanner::CountVTableSlots(entry.vtable);
    Core::Logger::Info("RTTI %-34s -> vtable=0x%llX (%zu slots)",
                       label, static_cast<unsigned long long>(entry.vtable), entry.slots);
    g_tables.push_back(std::move(entry));
}

} // namespace

void VehicleScanner::Initialize() {
    std::lock_guard<std::mutex> lock(g_scanMutex);
    g_tables.clear();

    Core::Logger::Info("Starting Phase 3B RTTI VTable scan...");
    Resolve("hknpVehicleInstance",               ".?AVhknpVehicleInstance@@");
    Resolve("hknpVehicleDefaultAnalogDriverInput", ".?AVhknpVehicleDefaultAnalogDriverInput@@");
    Resolve("hknpVehicleDefaultSteering",         ".?AVhknpVehicleDefaultSteering@@");
    Resolve("hknpVehicleDefaultSuspension",       ".?AVhknpVehicleDefaultSuspension@@");
    Resolve("hknpVehicleDefaultEngine",           ".?AVhknpVehicleDefaultEngine@@");
    Resolve("hknpVehicleDefaultTransmission",     ".?AVhknpVehicleDefaultTransmission@@");
    Resolve("hknpVehicleDefaultBrake",            ".?AVhknpVehicleDefaultBrake@@");
    Resolve("hknpVehicleRayCastWheelCollide",     ".?AVhknpVehicleRayCastWheelCollide@@");
    Resolve("hknpTyremarksWheel",                 ".?AVhknpTyremarksWheel@@");
}

std::vector<ResolvedVTable> VehicleScanner::GetResolvedSnapshot() {
    std::lock_guard<std::mutex> lock(g_scanMutex);
    return g_tables;
}

} // namespace MafiaWheel::Game
