#include "CarSteerProbe.hpp"
#include "config/Config.hpp"
#include "core/Logger.hpp"
#include "input/DirectInputWheel.hpp"

#include <MinHook.h>
#include <intrin.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>

#pragma intrinsic(_ReturnAddress)

namespace MafiaWheel::Game {

namespace {

using SteerFn = void(__fastcall*)(void* self, float steer);
using ThrottleFn = void(__fastcall*)(void* self, float throttle);
using BrakeFn = void(__fastcall*)(void* self, float brake, uint8_t unk);
using HandbrakeFn = void(__fastcall*)(void* self, uint8_t on);
using PlayerInputCtrlFn = void(__fastcall*)(void* car, void* inputStruct, uint8_t flag);
using WheelSteerAFn = void(__fastcall*)(void* self, float dt);
using SetVibrationFn = bool(__fastcall*)(void* pad, float leftMotor, float rightMotor);
using MotorSetGearFn = bool(__fastcall*)(void* motor, int gear);
using MotorUpdateFn = float(__fastcall*)(void* motor, float dt, float throttle, float wheelOmega, uint8_t flag);
using MotorDriveTorqueFn = float(__fastcall*)(void* motor, float engineTorque);
using MotorWheelTorqueFn = float(__fastcall*)(void* motor);
using MotorClutchRampFn = void(__fastcall*)(void* motor, float targetClutch, float dt);
using WheelHoldImpulseFn = float(__fastcall*)(void* self, float val1, float val2);

SteerFn g_origSteer = nullptr;
ThrottleFn g_origThrottle = nullptr;
BrakeFn g_origBrake = nullptr;
HandbrakeFn g_origHandbrake = nullptr;
PlayerInputCtrlFn g_origPlayerInputCtrl = nullptr;
WheelSteerAFn g_origWheelSteerA = nullptr;
SetVibrationFn g_origSetVibration = nullptr;
MotorSetGearFn g_origMotorSetGear = nullptr;
MotorUpdateFn g_origMotorUpdate = nullptr;
MotorDriveTorqueFn g_origMotorDriveTorque = nullptr;
MotorWheelTorqueFn g_origMotorWheelTorque = nullptr;
MotorClutchRampFn g_origMotorClutchRamp = nullptr;
WheelHoldImpulseFn g_origWheelHoldImpulse = nullptr;

void* g_steerTarget = nullptr;
void* g_throttleTarget = nullptr;
void* g_brakeTarget = nullptr;
void* g_handbrakeTarget = nullptr;
void* g_playerInputCtrlTarget = nullptr;
void* g_wheelSteerATarget = nullptr;
void* g_setVibrationTarget = nullptr;
void* g_motorSetGearTarget = nullptr;
void* g_motorUpdateTarget = nullptr;
void* g_motorDriveTorqueTarget = nullptr;
void* g_motorWheelTorqueTarget = nullptr;
void* g_motorClutchRampTarget = nullptr;
void* g_wheelHoldImpulseTarget = nullptr;

std::mutex g_mutex;
SteerProbeSnapshot g_snap{};
TransmissionCommand g_txCmd{};
uintptr_t g_moduleBase = 0;
uintptr_t g_playerSelf = 0;
uintptr_t g_playerMotor = 0;
uintptr_t g_stalledCarAddr = 0;
float g_manualThrottleOut = 0.0f;
float g_manualBrakeOut = 0.0f;
uint64_t g_playerLastTick = 0;
uint64_t g_lastPlayerInputTick = 0;
uint32_t g_dbgDriveCalls = 0;
uint32_t g_dbgWheelTqCalls = 0;
uint32_t g_dbgHoldSkipped = 0;
uint64_t g_dbgLastLogTick = 0;
uintptr_t g_lastIdentifiedSelf = 0;
const VehiclePhysicsProfile* g_activeProfile = nullptr;
thread_local bool t_allowGearChange = false;

constexpr int kSteerPattern[] = {
    0xF3, 0x0F, 0x10, 0x15, -1, -1, -1, -1,
    0x0F, 0x28, 0xC1,
    0xF3, 0x0F, 0x5C, 0xC2,
    0x0F, 0x57, 0xE4,
    0x0F, 0x2F, 0xC4,
    0x72, -1,
    0x0F, 0x28, 0xCA,
    0xF3, 0x0F, 0x10, 0x1D, -1, -1, -1, -1,
    0x0F, 0x28, 0xC3,
    0xF3, 0x0F, 0x5C, 0xC1,
};

constexpr int kThrottlePattern[] = {
    0x0F, 0x28, 0xC1,
    0x0F, 0x57, 0xE4,
    0xF3, 0x0F, 0x5C, 0x05, -1, -1, -1, -1,
    0x0F, 0x28, 0xD9,
    0x0F, 0x2F, 0xC4,
    0x72, 0x05,
    0x0F, 0x28, 0xD1,
    0xEB, 0x03,
    0x0F, 0x28, 0xD4,
    0xF3, 0x0F, 0x10, 0x0D, -1, -1, -1, -1,
    0x0F, 0x28, 0xC2,
    0xF3, 0x0F, 0x5C, 0xC1,
};

constexpr int kBrakePattern[] = {
    0x48, 0x83, 0xEC, 0x18,
    0x0F, 0x28, 0xC1,
    0x0F, 0x57, 0xDB,
    0xF3, 0x0F, 0x5C, 0x05, -1, -1, -1, -1,
    0x0F, 0x2F, 0xC3,
    0x72, 0x05,
    0x0F, 0x28, 0xD1,
    0xEB, 0x03,
    0x0F, 0x28, 0xD3,
    0xF3, 0x0F, 0x10, 0x25, -1, -1, -1, -1,
};

constexpr int kHandbrakePattern[] = {
    0x48, 0x8B, 0x81, 0x60, 0x03, 0x00, 0x00,
    0x48, 0x8B, 0x48, 0x08,
    0x48, 0x8B, 0x09,
    0x48, 0x85, 0xC9,
    0x0F, 0x85, -1, -1, -1, -1,
    0xC3,
};

constexpr int kPlayerInputCtrlPattern[] = {
    0x48, 0x89, 0x5C, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x20,
    0xF6, 0x81, 0xF0, 0x1E, 0x00, 0x00, 0x01,
    0x48, 0x8B, 0xFA, 0x48, 0x8B, 0xD9,
    0x0F, 0x84, -1, -1, -1, -1,
    0x80, 0xB9, 0xE9, 0x21, 0x00, 0x00, 0x00,
    0x0F, 0x85, -1, -1, -1, -1,
};

constexpr int kWheelSteerAPattern[] = {
    0x48, 0x8B, 0xC4, 0x55, 0x53, 0x48, 0x8D, 0x68, 0xC8,
    0x48, 0x81, 0xEC, 0x28, 0x01, 0x00, 0x00,
    0xF3, 0x0F, 0x10, 0x81, 0xDC, 0x0A, 0x00, 0x00,
    0x48, 0x8B, 0xD9,
    0x0F, 0x29, 0x78, 0xB8, 0x0F, 0x28, 0xF9, 0x0F, 0x29, 0x70, 0xC8,
};

constexpr int kSetVibrationPattern[] = {
    0x48, 0x83, 0xEC, 0x28,
    0xF3, 0x0F, 0x59, 0x0D, -1, -1, -1, -1,
    0x48, 0x8D, 0x51, 0x40,
    0xF3, 0x0F, 0x59, 0x15, -1, -1, -1, -1,
    0xF3, 0x48, 0x0F, 0x2C, 0xC1,
    0x66, 0x89, 0x02,
    0xF3, 0x48, 0x0F, 0x2C, 0xC2,
    0x66, 0x89, 0x41, 0x42,
    0x8B, 0x49, 0x10,
};

constexpr int kMotorSetGearPattern[] = {
    0x3B, 0x91, 0xB4, 0x00, 0x00, 0x00, 0x7E, 0x03, 0x32, 0xC0, 0xC3, 0x8B,
    0x81, 0x9C, 0x01, 0x00, 0x00, 0x03, 0xD0, 0x78, 0xF3, 0x44, 0x8B, 0x81,
};

constexpr int kMotorUpdatePattern[] = {
    0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10, 0x57, 0x48,
    0x83, 0xEC, 0x70, 0x8B, 0xB1, 0x98, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xD9,
};

constexpr int kMotorDriveTorquePattern[] = {
    0x48, 0x63, 0x81, 0xB8, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0xC1, 0x0F, 0x57,
    0xDB, 0x3B, 0x81, 0x9C, 0x01, 0x00, 0x00, 0x75, 0x03, 0x0F, 0x28, 0xCB,
};

constexpr int kMotorWheelTorquePattern[] = {
    0x48, 0x63, 0x81, 0xB8, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0xC1, 0x3B, 0x81,
    0x9C, 0x01, 0x00, 0x00, 0x74, 0x4E,
};

constexpr int kMotorClutchRampPattern[] = {
    0xF3, 0x0F, 0x10, 0x25, -1, -1, -1, -1, 0x0F, 0x28, 0xC1, 0xF3,
    0x0F, 0x5C, 0xC4, 0x0F, 0x57, 0xDB, 0x0F, 0x2F, 0xC3, 0x73, 0x03, 0x0F,
};

constexpr int kWheelHoldImpulsePattern[] = {
    0x48, 0x8B, 0x81, 0xF8, 0x04, 0x00, 0x00, 0x45, 0x33, 0xD2, 0x48, 0x2B,
    0x81, 0xF0, 0x04, 0x00, 0x00,
};

uintptr_t ScanUnique(const char* name, const int* pattern, size_t patLen) {
    const uintptr_t base = g_moduleBase ? g_moduleBase : reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
    g_moduleBase = base;
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
    const auto* sec = IMAGE_FIRST_SECTION(nt);

    uintptr_t found = 0;
    int matches = 0;
    for (WORD s = 0; s < nt->FileHeader.NumberOfSections; ++s) {
        if ((sec[s].Characteristics & IMAGE_SCN_MEM_EXECUTE) == 0) continue;
        const auto* bytes = reinterpret_cast<const uint8_t*>(base + sec[s].VirtualAddress);
        const size_t size = sec[s].Misc.VirtualSize;
        if (size < patLen) continue;

        for (size_t i = 0; i + patLen <= size; ++i) {
            bool ok = true;
            for (size_t k = 0; k < patLen; ++k) {
                if (pattern[k] >= 0 && bytes[i + k] != static_cast<uint8_t>(pattern[k])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                ++matches;
                if (!found) found = reinterpret_cast<uintptr_t>(bytes + i);
            }
        }
    }

    Core::Logger::Info("Pattern %-14s -> %d match(es), addr=0x%llX",
                       name, matches, static_cast<unsigned long long>(found));
    return matches == 1 ? found : 0;
}

bool IsReadablePtr(uintptr_t addr, size_t size) {
    if (addr < 0x10000) return false;
    MEMORY_BASIC_INFORMATION mbi{};
    if (!VirtualQuery(reinterpret_cast<const void*>(addr), &mbi, sizeof(mbi))) return false;
    if (mbi.State != MEM_COMMIT) return false;
    const DWORD prot = mbi.Protect & 0xFF;
    const bool ok = (prot == PAGE_READONLY || prot == PAGE_READWRITE ||
                     prot == PAGE_EXECUTE_READ || prot == PAGE_EXECUTE_READWRITE);
    return ok && (addr + size <= reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize);
}

bool IsPlayerSteerCallerRva(uintptr_t rva) {
    // 0x258627F (and 0x258644C) are the exclusive player vehicle controller call sites to SetSteer
    return (rva == 0x258627F || rva == 0x258644C);
}

const VehiclePhysicsProfile* MatchProfileByString(const char* str) {
    if (!str) return nullptr;
    const VehiclePhysicsProfile* best = nullptr;
    size_t bestLen = 0;
    for (size_t i = 0; i < kVehiclePhysicsDbCount; ++i) {
        const char* id = kVehiclePhysicsDb[i].id;
        if (std::strstr(str, id) != nullptr) {
            const size_t len = std::strlen(id);
            if (len > bestLen) {
                best = &kVehiclePhysicsDb[i];
                bestLen = len;
            }
        }
    }
    return best;
}

const VehiclePhysicsProfile* IdentifyVehicleProfile(uintptr_t carAddr, const SteerProbeSnapshot& snap) {
    // 1. Scan shallow pointers on C_Car (0x00..0x240) for model ID string (e.g. "bolt_ace", "carrozella_c_series")
    if (IsReadablePtr(carAddr, 0x240)) {
        for (size_t off = 0; off < 0x240; off += sizeof(uintptr_t)) {
            const uintptr_t ptr = *reinterpret_cast<const uintptr_t*>(carAddr + off);
            if (IsReadablePtr(ptr, 32)) {
                const char* s = reinterpret_cast<const char*>(ptr);
                if (s[0] >= 'a' && s[0] <= 'z' && s[1] >= 'a' && s[1] <= 'z') {
                    char buf[64]{};
                    std::memcpy(buf, s, 63);
                    if (const auto* match = MatchProfileByString(buf)) {
                        return match;
                    }
                }
                if (IsReadablePtr(ptr, 0x40)) {
                    for (size_t sub = 0x08; sub <= 0x28; sub += 4) {
                        const char* ss = reinterpret_cast<const char*>(ptr + sub);
                        if (ss[0] >= 'a' && ss[0] <= 'z' && ss[1] >= 'a' && ss[1] <= 'z') {
                            char buf[64]{};
                            std::memcpy(buf, ss, 63);
                            if (const auto* match = MatchProfileByString(buf)) {
                                return match;
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Fallback: multi-feature physical signature match (drivetrain, gears, steering lock, RPM bounds, static load)
    const float degLo = snap.steerAngleMaxLo * 57.29578f;
    const float rpmIdle = snap.motorIdleAv * 9.5492966f;
    const float rpmMax = snap.motorMaxAv * 9.5492966f;
    const int expectedGearCount = snap.motorMaxGears + 1;
    const float totalWheelLoadN = snap.frontLeftLoad + snap.frontRightLoad + snap.rearLeftLoad + snap.rearRightLoad;
    const float estMassKg = (totalWheelLoadN > 1000.0f) ? (totalWheelLoadN / 9.81f) : 0.0f;

    const VehiclePhysicsProfile* best = &kVehiclePhysicsDb[0];
    float bestScore = 1e9f;
    for (size_t i = 0; i < kVehiclePhysicsDbCount; ++i) {
        const auto& p = kVehiclePhysicsDb[i];
        float score = std::abs(p.steerAngleMaxLo - degLo) * 1.5f;
        if (p.isFwd != snap.isFrontWheelDrive) {
            score += 40.0f;
        }
        if (snap.motorMaxGears > 0) {
            score += static_cast<float>(std::abs(p.gearCount - expectedGearCount)) * 12.0f;
        }
        if (rpmIdle > 150.0f) {
            score += std::abs(p.rpmMin - rpmIdle) / 35.0f;
        }
        if (rpmMax > 800.0f) {
            const float dMax = (std::min)(std::abs(p.rpmMax - rpmMax), std::abs(p.rpmMaxMax - rpmMax));
            score += dMax / 140.0f;
        }
        if (estMassKg > 200.0f) {
            score += std::abs(p.massKg - estMassKg) / 160.0f;
        }
        if (snap.wheelCount == 2 && std::strstr(p.id, "moto") == nullptr && std::strstr(p.id, "waybar") == nullptr) {
            score += 60.0f;
        }
        if (score < bestScore) {
            bestScore = score;
            best = &p;
        }
    }
    return best;
}

void UpdatePlayerTelemetry(uintptr_t selfAddr, float steerVal) {
    const float speedMps = IsReadablePtr(selfAddr + 0x9A0, sizeof(float))
        ? *reinterpret_cast<const float*>(selfAddr + 0x9A0)
        : 0.0f;
    g_snap.speedKmh = speedMps * 3.6f;
    g_snap.appliedSteer = steerVal;

    // car = self - 0xF8
    const uintptr_t carAddr = selfAddr - 0xF8;
    if (IsReadablePtr(selfAddr + 0x2088, 12)) {
        g_snap.forwardX = *reinterpret_cast<const float*>(selfAddr + 0x2088);
        g_snap.forwardZ = *reinterpret_cast<const float*>(selfAddr + 0x2090);
    }
    if (IsReadablePtr(selfAddr + 0x40C, 12) && IsReadablePtr(selfAddr + 0x388, 0x30)) {
        // World velocity (Z-up: X=East, Y=North, Z=Up)
        const float vx = *reinterpret_cast<const float*>(selfAddr + 0x40C);
        const float vy = *reinterpret_cast<const float*>(selfAddr + 0x410);
        const float vz = *reinterpret_cast<const float*>(selfAddr + 0x414);
        // 3x4 world transform starting at self + 0x388:
        // col0 (0x388, 0x398, 0x3A8) = Right (local X)
        // col1 (0x38C, 0x39C, 0x3AC) = Forward (local Y, verified at 0x141C0E2AF -> self+0x9A8)
        // col2 (0x390, 0x3A0, 0x3B0) = Up (local Z)
        const float rx = *reinterpret_cast<const float*>(selfAddr + 0x388);
        const float ry = *reinterpret_cast<const float*>(selfAddr + 0x398);
        const float rz = *reinterpret_cast<const float*>(selfAddr + 0x3A8);
        const float fx = *reinterpret_cast<const float*>(selfAddr + 0x38C);
        const float fy = *reinterpret_cast<const float*>(selfAddr + 0x39C);
        const float fz = *reinterpret_cast<const float*>(selfAddr + 0x3AC);
        const float ux = *reinterpret_cast<const float*>(selfAddr + 0x390);
        const float uy = *reinterpret_cast<const float*>(selfAddr + 0x3A0);
        const float uz = *reinterpret_cast<const float*>(selfAddr + 0x3B0);

        g_snap.velX = vx;
        g_snap.velY = vy;
        g_snap.velZ = vz;
        g_snap.vForward = vx * fx + vy * fy + vz * fz;
        g_snap.vLateral = vx * rx + vy * ry + vz * rz;
        g_snap.vVertical = vx * ux + vy * uy + vz * uz;
        g_snap.chassisForwardZ = fz;
        g_snap.chassisUpZ = uz;
        g_snap.slipAngleRad = (std::abs(g_snap.vForward) > 0.5f || std::abs(g_snap.vLateral) > 0.5f)
            ? std::atan2(g_snap.vLateral, (std::max)(std::abs(g_snap.vForward), 0.5f))
            : 0.0f;

        if (IsReadablePtr(selfAddr + 0x418, 12)) {
            const float wx = *reinterpret_cast<const float*>(selfAddr + 0x418);
            const float wy = *reinterpret_cast<const float*>(selfAddr + 0x41C);
            const float wz = *reinterpret_cast<const float*>(selfAddr + 0x420);
            g_snap.pitchRate = wx * rx + wy * ry + wz * rz;
            g_snap.rollRate = wx * fx + wy * fy + wz * fz;
            g_snap.yawRate = wx * ux + wy * uy + wz * uz;
        }
    }
    if (IsReadablePtr(selfAddr + 0xA58, sizeof(float))) {
        g_snap.steerAngleMaxLo = *reinterpret_cast<const float*>(selfAddr + 0xA58);
    }
    if (IsReadablePtr(selfAddr + 0xA28, sizeof(float))) {
        g_snap.actualSteerRad = *reinterpret_cast<const float*>(selfAddr + 0xA28);
    }
    g_snap.steerDamage = 0.0f;
    if (IsReadablePtr(selfAddr + 0x4F0, 16)) {
        const uintptr_t wBegin = *reinterpret_cast<const uintptr_t*>(selfAddr + 0x4F0);
        const uintptr_t wEnd = *reinterpret_cast<const uintptr_t*>(selfAddr + 0x4F8);
        if (wEnd >= wBegin && (wEnd - wBegin) <= 16 * sizeof(uintptr_t)) {
            const int axleCount = static_cast<int>((wEnd - wBegin) / sizeof(uintptr_t));
            if (axleCount > 0 && IsReadablePtr(wBegin, static_cast<size_t>(axleCount) * sizeof(uintptr_t))) {
                float flLoad = 0.0f, frLoad = 0.0f, rlLoad = 0.0f, rrLoad = 0.0f;
                float flComp = 0.0f, frComp = 0.0f, rlComp = 0.0f, rrComp = 0.0f;
                float flOmega = 0.0f, frOmega = 0.0f, rlOmega = 0.0f, rrOmega = 0.0f;
                float flSlipLat = 0.0f, frSlipLat = 0.0f;
                float frontRadius = 0.38f, flRad = 0.38f, frRad = 0.38f;
                float rearRadius = 0.38f, rlRad = 0.38f, rrRad = 0.38f;
                float frontOmegaSum = 0.0f, rearOmegaSum = 0.0f;
                int frontCount = 0, rearCount = 0;
                bool flGround = true, frGround = true, rlGround = true, rrGround = true;
                bool flFlat = false, frFlat = false;
                uint32_t frontSurfMatL = 0, frontSurfMatR = 0;
                float frontSurfGripL = 1.0f, frontSurfGripR = 1.0f;
                bool looksLikeBike = false;
                bool frontDriven = false;

                for (int i = 0; i < axleCount; ++i) {
                    const uintptr_t axle = *reinterpret_cast<const uintptr_t*>(wBegin + static_cast<size_t>(i) * sizeof(uintptr_t));
                    if (!IsReadablePtr(axle, 0xF10)) continue;

                    const uint32_t wFlags = *reinterpret_cast<const uint32_t*>(axle + 0xF04);
                    const bool isSteerable = (wFlags & 2u) != 0;
                    const bool isDriven = (wFlags & 4u) != 0;
                    const float loadL = *reinterpret_cast<const float*>(axle + 0x768);
                    const float loadR = *reinterpret_cast<const float*>(axle + 0xD88);
                    const float restLen = *reinterpret_cast<const float*>(axle + 0xEEC);
                    const float curLenL = *reinterpret_cast<const float*>(axle + 0x754);
                    const float curLenR = *reinterpret_cast<const float*>(axle + 0xD74);
                    const float compL = (restLen > 0.05f) ? std::clamp((restLen - curLenL) / restLen, 0.0f, 1.5f) : curLenL;
                    const float compR = (restLen > 0.05f) ? std::clamp((restLen - curLenR) / restLen, 0.0f, 1.5f) : curLenR;
                    const float omegaL = *reinterpret_cast<const float*>(axle + 0x720);
                    const float omegaR = *reinterpret_cast<const float*>(axle + 0xD40);
                    const float radiusL = *reinterpret_cast<const float*>(axle + 0x684);
                    const float radiusR = *reinterpret_cast<const float*>(axle + 0xCA4);
                    const float slipLatL = *reinterpret_cast<const float*>(axle + 0x700);
                    const float slipLatR = *reinterpret_cast<const float*>(axle + 0xD20);
                    const uint32_t subFlagsL = *reinterpret_cast<const uint32_t*>(axle + 0x748);
                    const uint32_t subFlagsR = *reinterpret_cast<const uint32_t*>(axle + 0xD68);
                    const uint16_t surfMatL = *reinterpret_cast<const uint16_t*>(axle + 0x61C);
                    const uint16_t surfMatR = *reinterpret_cast<const uint16_t*>(axle + 0xC3C);
                    const float surfGripL = *reinterpret_cast<const float*>(axle + 0x7AC);
                    const float surfGripR = *reinterpret_cast<const float*>(axle + 0xDCC);
                    const float localX = *reinterpret_cast<const float*>(axle + 0x360);
                    if (std::abs(localX) < 0.05f && std::abs(curLenR) < 0.0001f && std::abs(omegaR) < 0.0001f) {
                        looksLikeBike = true;
                    }
                    const float axleOmega = looksLikeBike ? std::abs(omegaL) : 0.5f * (std::abs(omegaL) + std::abs(omegaR));

                    if (isSteerable) {
                        frontDriven = frontDriven || isDriven;
                        frontOmegaSum += axleOmega;
                        ++frontCount;
                        flLoad = loadL;
                        frLoad = looksLikeBike ? loadL : loadR;
                        flComp = compL;
                        frComp = looksLikeBike ? compL : compR;
                        flOmega = std::abs(omegaL);
                        frOmega = looksLikeBike ? flOmega : std::abs(omegaR);
                        flSlipLat = slipLatL;
                        frSlipLat = looksLikeBike ? slipLatL : slipLatR;
                        if (radiusL > 0.12f && radiusL < 1.2f) flRad = radiusL;
                        if (radiusR > 0.12f && radiusR < 1.2f) frRad = radiusR;
                        frontRadius = looksLikeBike ? flRad : 0.5f * (flRad + frRad);
                        // sub+0x5B0 bit 0 (+0x748/+0xD68) is the native per-wheel ground contact flag (0x1B9DE34)
                        flGround = (subFlagsL & 1u) != 0;
                        frGround = looksLikeBike ? flGround : ((subFlagsR & 1u) != 0);
                        // Flat/popped tire detection strictly via physical tire radius collapse (>5 cm smaller than opposite wheel)
                        flFlat = !looksLikeBike && (flRad > 0.12f) && (frRad > 0.12f) && ((frRad - flRad) > 0.05f);
                        frFlat = !looksLikeBike && (flRad > 0.12f) && (frRad > 0.12f) && ((flRad - frRad) > 0.05f);
                        frontSurfMatL = surfMatL;
                        frontSurfMatR = looksLikeBike ? surfMatL : surfMatR;
                        frontSurfGripL = surfGripL;
                        frontSurfGripR = looksLikeBike ? surfGripL : surfGripR;
                    } else {
                        rearOmegaSum += axleOmega;
                        ++rearCount;
                        rlLoad = loadL;
                        rrLoad = looksLikeBike ? loadL : loadR;
                        rlComp = compL;
                        rrComp = looksLikeBike ? compL : compR;
                        rlOmega = std::abs(omegaL);
                        rrOmega = looksLikeBike ? rlOmega : std::abs(omegaR);
                        if (radiusL > 0.12f && radiusL < 1.2f) rlRad = radiusL;
                        if (radiusR > 0.12f && radiusR < 1.2f) rrRad = radiusR;
                        rearRadius = looksLikeBike ? rlRad : 0.5f * (rlRad + rrRad);
                        rlGround = (subFlagsL & 1u) != 0;
                        rrGround = looksLikeBike ? rlGround : ((subFlagsR & 1u) != 0);
                    }
                }

                g_snap.isMotorcycle = looksLikeBike;
                g_snap.isFrontWheelDrive = !looksLikeBike && frontDriven;
                g_snap.wheelCount = looksLikeBike ? 2 : (axleCount * 2);
                g_snap.frontLeftLoad = flLoad;
                g_snap.frontRightLoad = frLoad;
                g_snap.rearLeftLoad = rlLoad;
                g_snap.rearRightLoad = rrLoad;
                g_snap.frontLeftComp = flComp;
                g_snap.frontRightComp = frComp;
                g_snap.rearLeftComp = rlComp;
                g_snap.rearRightComp = rrComp;
                g_snap.frontWheelOmega = frontCount ? (frontOmegaSum / static_cast<float>(frontCount)) : 0.0f;
                g_snap.frontLeftOmega = flOmega;
                g_snap.frontRightOmega = frOmega;
                g_snap.rearWheelOmega = rearCount ? (rearOmegaSum / static_cast<float>(rearCount)) : 0.0f;
                g_snap.rearLeftOmega = rlOmega;
                g_snap.rearRightOmega = rrOmega;
                g_snap.frontWheelRadius = frontRadius;
                g_snap.rearWheelRadius = rearRadius;
                g_snap.frontLeftRadius = flRad;
                g_snap.frontRightRadius = frRad;
                g_snap.frontLeftSlipLat = flSlipLat;
                g_snap.frontRightSlipLat = frSlipLat;
                g_snap.frontLeftOnGround = flGround;
                g_snap.frontRightOnGround = frGround;
                g_snap.rearLeftOnGround = rlGround;
                g_snap.rearRightOnGround = rrGround;
                g_snap.frontLeftFlat = flFlat;
                g_snap.frontRightFlat = frFlat;
                g_snap.frontSurfaceMat = frontSurfMatL;
                g_snap.frontRightSurfaceMat = frontSurfMatR;
                g_snap.frontLeftSurfaceGrip = frontSurfGripL;
                g_snap.frontRightSurfaceGrip = frontSurfGripR;
                g_snap.steerDamage = (flFlat || frFlat) ? 1.0f : 0.0f;
            }
        }
    }
    if (IsReadablePtr(carAddr + 0x1281, 1)) {
        const uint8_t flags = *reinterpret_cast<const uint8_t*>(carAddr + 0x1280);
        g_snap.engineOn = ((flags >> 2) & 1) != 0;
    }

    // motor = [[[car + 0x458] + 8]]
    if (IsReadablePtr(carAddr + 0x458, sizeof(uintptr_t))) {
        const uintptr_t p1 = *reinterpret_cast<const uintptr_t*>(carAddr + 0x458);
        if (IsReadablePtr(p1 + 8, sizeof(uintptr_t))) {
            const uintptr_t p2 = *reinterpret_cast<const uintptr_t*>(p1 + 8);
            if (IsReadablePtr(p2, sizeof(uintptr_t))) {
                const uintptr_t motor = *reinterpret_cast<const uintptr_t*>(p2);
                if (IsReadablePtr(motor + 0x1A0, 4)) {
                    const bool newMotor = (motor != g_playerMotor);
                    g_playerMotor = motor;
                    const float curRot = *reinterpret_cast<const float*>(motor + 0x14);
                    const float minRot = *reinterpret_cast<const float*>(motor + 0x24);
                    const float midRot = *reinterpret_cast<const float*>(motor + 0x28);
                    const float maxRot = *reinterpret_cast<const float*>(motor + 0x2C);
                    const float peakStartRot = *reinterpret_cast<const float*>(motor + 0x30);
                    const float peakEndRot = *reinterpret_cast<const float*>(motor + 0x34);
                    g_snap.engineRpmNorm = (maxRot > 0.001f) ? std::clamp(curRot / maxRot, 0.0f, 1.0f) : 0.0f;
                    g_snap.motorIdleAv = minRot;
                    g_snap.motorAvPeakStart = peakStartRot;
                    g_snap.motorAvPeakEnd = peakEndRot;
                    g_snap.motorAvMid = midRot;
                    g_snap.motorMaxAv = maxRot;
                    const float tqIdle = *reinterpret_cast<const float*>(motor + 0x38);
                    const float tqPeak = *reinterpret_cast<const float*>(motor + 0x3C);
                    const float tqMid = *reinterpret_cast<const float*>(motor + 0x40);
                    const float tqMax = *reinterpret_cast<const float*>(motor + 0x44);
                    const float tqScaleA = *reinterpret_cast<const float*>(motor + 0x4C);
                    const float tqScaleB = *reinterpret_cast<const float*>(motor + 0x50);
                    const float ebTq = *reinterpret_cast<const float*>(motor + 0x54);
                    const float tqScaleC = IsReadablePtr(motor + 0x1CC, 4)
                        ? *reinterpret_cast<const float*>(motor + 0x1CC)
                        : 1.0f;
                    const float combinedScale = tqScaleA * tqScaleB * tqScaleC;
                    g_snap.motorTqIdle = tqIdle;
                    g_snap.motorTqPeak = tqPeak;
                    g_snap.motorTqMid = tqMid;
                    g_snap.motorTqMax = tqMax;
                    g_snap.motorTorqueScale = (combinedScale > 0.05f && combinedScale < 5.0f) ? combinedScale : 1.0f;
                    g_snap.motorMaxTorque = (std::max)({ tqIdle, tqPeak, tqMid }) * g_snap.motorTorqueScale;
                    g_snap.motorEngineBrakeTq = (ebTq > 0.1f && ebTq < 2000.0f) ? (ebTq * g_snap.motorTorqueScale) : 0.0f;
                    const float nativeClutchMax = *reinterpret_cast<const float*>(motor + 0x8C);
                    g_snap.motorClutchMaxTorque = (nativeClutchMax > 10.0f && nativeClutchMax < 10000.0f) ? nativeClutchMax : 0.0f;
                    g_snap.motorInertia = *reinterpret_cast<const float*>(motor + 0x58);
                    const int diffIdx = *reinterpret_cast<const int*>(motor + 0xA0);
                    if (diffIdx >= 0 && diffIdx < 4 && IsReadablePtr(motor + 0xA4 + static_cast<size_t>(diffIdx) * 4, 4)) {
                        g_snap.motorFinalDrive = *reinterpret_cast<const float*>(motor + 0xA4 + static_cast<size_t>(diffIdx) * 4);
                    }
                    const int g1 = *reinterpret_cast<const int*>(motor + 0xB8);
                    const int g2 = *reinterpret_cast<const int*>(motor + 0x19C);
                    g_snap.currentGear = g1 - g2;
                    g_snap.motorMaxGears = std::clamp(*reinterpret_cast<const int*>(motor + 0xB4), 2, 6);
                    float rawReverseRatio = 0.0f;
                    for (int g = -1; g <= 6; ++g) {
                        const int rawIdx = g + g2;
                        if (rawIdx >= 0 && rawIdx < 10 && IsReadablePtr(motor + 0xC0 + static_cast<size_t>(rawIdx) * 20, 4)) {
                            float ratio = *reinterpret_cast<const float*>(motor + 0xC0 + static_cast<size_t>(rawIdx) * 20);
                            if (g == -1) {
                                rawReverseRatio = ratio;
                                if (ratio > 0.0f) ratio = -ratio;
                            }
                            g_snap.gearRatios[g + 1] = ratio;
                        }
                    }
                    if (newMotor) {
                        Core::Logger::Info("Motor SI: idle=%.1f pk=%.1f..%.1f mid=%.1f max=%.1f | tq=[%.0f,%.0f,%.0f,%.0f]x%.2f ebTq=%.1f J=%.3f diff=%.2f gears=%d rawR=%.2f r1=%.2f r2=%.2f",
                                           g_snap.motorIdleAv, g_snap.motorAvPeakStart, g_snap.motorAvPeakEnd, g_snap.motorAvMid, g_snap.motorMaxAv,
                                           g_snap.motorTqIdle, g_snap.motorTqPeak, g_snap.motorTqMid, g_snap.motorTqMax,
                                           g_snap.motorTorqueScale, g_snap.motorEngineBrakeTq, g_snap.motorInertia,
                                           g_snap.motorFinalDrive, g_snap.motorMaxGears,
                                           rawReverseRatio, g_snap.gearRatios[2], g_snap.gearRatios[3]);
                    }
                    if (g_txCmd.manualActive && (GetTickCount64() - g_dbgLastLogTick) >= 2000) {
                        g_dbgLastLogTick = GetTickCount64();
                        const float b9c4 = IsReadablePtr(selfAddr + 0x9C4, 4) ? *reinterpret_cast<const float*>(selfAddr + 0x9C4) : -1.0f;
                        const float b9c8 = IsReadablePtr(selfAddr + 0x9C8, 4) ? *reinterpret_cast<const float*>(selfAddr + 0x9C8) : -1.0f;
                        const float b9d0 = IsReadablePtr(selfAddr + 0x9D0, 4) ? *reinterpret_cast<const float*>(selfAddr + 0x9D0) : -1.0f;
                        const uint64_t f1188 = IsReadablePtr(selfAddr + 0x1188, 8) ? *reinterpret_cast<const uint64_t*>(selfAddr + 0x1188) : 0;
                        Core::Logger::Info("P5DBG: gSim=%d gGame=%d cl=%.2f tq=%.0f av=%.1f spd=%.1f | 9C4=%.2f 9C8=%.2f 9D0=%.2f f1188=0x%llX | calls drv=%u wtq=%u hld=%u",
                                           g_txCmd.targetGear, g_snap.currentGear, g_txCmd.clutchRatio, g_txCmd.clutchTorqueNm,
                                           g_txCmd.engineAv, g_snap.speedKmh, b9c4, b9c8, b9d0,
                                           static_cast<unsigned long long>(f1188),
                                           g_dbgDriveCalls, g_dbgWheelTqCalls, g_dbgHoldSkipped);
                    }
                    g_snap.manualActive = g_txCmd.manualActive;
                    g_snap.simGear = g_txCmd.targetGear;
                    g_snap.simEngineAv = g_txCmd.engineAv;
                    g_snap.simRpmNorm = g_txCmd.rpmNorm;
                    g_snap.simClutchRatio = g_txCmd.clutchRatio;
                    g_snap.simClutchTorqueNm = g_txCmd.clutchTorqueNm;
                    g_snap.simIgnitionOn = g_txCmd.ignitionOn;
                    g_snap.simStalled = g_txCmd.stalled;
                    g_snap.simCranking = g_txCmd.cranking;
                    g_snap.simGrinding = g_txCmd.grinding;
                    g_snap.simJudder = g_txCmd.judderIntensity;
                    g_snap.simGrindIntensity = g_txCmd.grindIntensity;
                }
            }
        }
    }

    if (selfAddr != g_lastIdentifiedSelf) {
        g_lastIdentifiedSelf = selfAddr;
        g_activeProfile = IdentifyVehicleProfile(carAddr, g_snap);
        if (g_activeProfile) {
            Core::Logger::Info("Identified vehicle profile: %s (mass=%.0f kg, caster=%.1f deg, fwd=%d)",
                               g_activeProfile->id, g_activeProfile->massKg, g_activeProfile->kpCaster,
                               g_snap.isFrontWheelDrive ? 1 : 0);
        }
    }
    g_snap.profile = g_activeProfile;
}

bool __fastcall HookedSetVibration(void* pad, float leftMotor, float rightMotor) {
    const uint64_t now = GetTickCount64();
    bool inCar = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_snap.gameRumbleLow = std::clamp(leftMotor, 0.0f, 1.0f);
        g_snap.gameRumbleHigh = std::clamp(rightMotor, 0.0f, 1.0f);
        inCar = (g_playerSelf != 0 && (now - g_playerLastTick) < 300 && !g_snap.isMotorcycle);
    }

    // Mute gamepad vibration while driving a car with the wheel; preserve full gamepad rumble on motorcycles
    if (inCar && Config::ConfigManager::Get().enabled) {
        return g_origSetVibration(pad, 0.0f, 0.0f);
    }
    return g_origSetVibration(pad, leftMotor, rightMotor);
}

void __fastcall HookedPlayerInputCtrl(void* car, void* inputStruct, uint8_t flag) {
    const uintptr_t carAddr = reinterpret_cast<uintptr_t>(car);
    const uintptr_t selfAddr = carAddr ? (carAddr + 0xF8) : 0;
    const uint64_t now = GetTickCount64();

    bool isBike = false;
    if (selfAddr) {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_playerSelf = selfAddr;
        g_playerLastTick = now;
        g_lastPlayerInputTick = now;
        isBike = (g_snap.playerVehicleSelf == selfAddr) && g_snap.isMotorcycle;
    }

    const auto& cfg = Config::ConfigManager::Get();
    const uintptr_t inAddr = reinterpret_cast<uintptr_t>(inputStruct);
    if (cfg.enabled && !isBike && inAddr && IsReadablePtr(inAddr, 0x10)) {
        auto* in = reinterpret_cast<uint8_t*>(inputStruct);
        const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();

        float steerAngleMaxLoRad = 0.62f;
        bool holdAtStop = false;
        bool manualReverse = false;
        const VehiclePhysicsProfile* activeProf = nullptr;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            if (g_snap.steerAngleMaxLo > 0.15f && g_snap.steerAngleMaxLo < 1.3f) {
                steerAngleMaxLoRad = g_snap.steerAngleMaxLo;
            }
            activeProf = g_activeProfile;
        }

        if (cfg.axes[static_cast<size_t>(Config::AxisRole::Steering)].axisIndex >= 0) {
            // 4.A BeamNG input.lua:594-610 + nine/burnside jbeam steeringWheelLock * 2
            float ival = std::clamp(ws.steering, -1.0f, 1.0f);
            const int lockType = cfg.steeringLockType;
            const float wheelDeg = std::clamp(cfg.wheelRotationDegrees, 180.0f, 1800.0f);
            const float steerLoDeg = steerAngleMaxLoRad * 57.29578f;
            float vehicleAngleDeg = 1440.0f; // BeamNG nine_suspension_F.jbeam: 720 * 2 = 1440 deg
            if (activeProf) {
                if (activeProf->massKg >= 3000.0f) {
                    vehicleAngleDeg = 1560.0f; // Heavy trucks / buses
                } else if (activeProf->steerAngleMaxLo <= 40.5f && activeProf->motorPower >= 75.0f) {
                    vehicleAngleDeg = (activeProf->steerAngleMaxLo <= 35.5f) ? 720.0f : 820.0f; // Race / sport quick-ratio
                } else if (activeProf->massKg < 750.0f) {
                    vehicleAngleDeg = 900.0f; // Bolt Ace cyclecar
                } else {
                    vehicleAngleDeg = 1440.0f; // Classic 1930s manual steering box (BeamNG nine)
                }
            } else {
                vehicleAngleDeg = std::clamp(steerLoDeg * 28.8f, 720.0f, 1440.0f);
            }
            const float relation = wheelDeg / vehicleAngleDeg;
            if (lockType == 1 || (lockType == 3 && relation >= 1.0f)) {
                ival = std::clamp(ival * relation, -1.0f, 1.0f);
            } else if (lockType == 2) {
                const float absI = std::abs(ival);
                const float edge = 2.0f * (std::max)(0.5f, absI) - 1.0f;
                const float nl = ((ival >= 0.0f) ? 1.0f : -1.0f) * (edge * edge) * (std::max)(0.0f, 1.0f - relation);
                ival = std::clamp(ival * relation + nl, -1.0f, 1.0f);
            }
            // PlayerInputCtrl negates [rdi + 0x00] via xorps before calling SetSteer
            *reinterpret_cast<float*>(in + 0x00) = -ival;
        }

        // 4.C BeamNG wheels.lua:619-622, 707 two-stage brake + hydraulic delay & combustionEngine.lua:740-750 throttle map
        static uint64_t s_lastPedalTick = 0;
        static float s_brakeHyd = 0.0f;
        static float s_throttleSmooth = 0.0f;
        const float pedalDt = (s_lastPedalTick > 0)
            ? std::clamp(static_cast<float>(now - s_lastPedalTick) * 0.001f, 0.001f, 0.05f)
            : 0.016f;
        s_lastPedalTick = now;

        const float rawThrottle = std::clamp(ws.throttle, 0.0f, 1.0f);
        float mappedThrottle = rawThrottle;
        if (cfg.throttleMapGain > 0.01f) {
            const float g = std::clamp(cfg.throttleMapGain, 0.0f, 1.0f);
            const float prog = std::pow(rawThrottle, 1.65f);
            const float blended = (1.0f - g) * rawThrottle + g * prog;
            const float tAlpha = std::clamp(pedalDt / (0.020f + 0.045f * g), 0.0f, 1.0f);
            s_throttleSmooth += (blended - s_throttleSmooth) * tAlpha;
            mappedThrottle = std::clamp(s_throttleSmooth, 0.0f, 1.0f);
        } else {
            s_throttleSmooth = rawThrottle;
        }

        const float rawBrake = std::clamp(ws.brake, 0.0f, 1.0f);
        const float bSplit = std::clamp(cfg.brakeInputSplit, 0.25f, 1.0f);
        const float bCoef = std::clamp(cfg.brakeSplitCoef, 0.50f, 2.50f);
        // BeamNG wheels.lua:609-610: never divide by bNorm so 0..bSplit stays true 1:1 without weakening initial braking
        const float twoStageBrake = std::clamp(
            (std::min)(rawBrake, bSplit) + (std::max)(rawBrake - bSplit, 0.0f) * bCoef,
            0.0f, 1.0f);
        if (cfg.brakeDelayMs > 0.5f) {
            // BeamNG wheels.lua:707, 1162-1171: per-vehicle hydraulic pressure delay (scaled by Mafia: DE m_BrakeReaction)
            const float vehBrakeScale = (activeProf && activeProf->brakeReactionSec > 0.05f)
                ? std::clamp(activeProf->brakeReactionSec / 0.30f, 0.55f, 1.55f)
                : 1.0f;
            const float tau = std::clamp(cfg.brakeDelayMs * vehBrakeScale, 0.0f, 160.0f) * 0.001f;
            const float rate = (twoStageBrake >= s_brakeHyd) ? (pedalDt / tau) : (pedalDt / (tau * 0.35f));
            s_brakeHyd += (twoStageBrake - s_brakeHyd) * std::clamp(rate, 0.0f, 1.0f);
        } else {
            s_brakeHyd = twoStageBrake;
        }

        const float targetThrottle = mappedThrottle;
        const float targetBrake = std::clamp(s_brakeHyd, 0.0f, 1.0f);
        bool crankingPulse = false;
        const bool bit9NoSwap = (carAddr && IsReadablePtr(carAddr + 0x1280, 4))
            ? (((*reinterpret_cast<const uint32_t*>(carAddr + 0x1280)) >> 9) & 1u) != 0
            : false;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            if (g_txCmd.manualActive) {
                // PlayerInputCtrl only swaps [in+0x04] and [in+0x08] in Reverse when bit 9 of car+0x1280 is 0
                manualReverse = (!bit9NoSwap) && (g_snap.currentGear < 0 || g_txCmd.targetGear < 0);
                crankingPulse = g_txCmd.cranking;
            } else if (g_snap.currentGear >= 1 && g_snap.speedKmh < 2.0f && targetBrake > 0.01f && targetBrake <= 0.15f) {
                // When stopped in a forward gear (auto mode), require > 15% brake to engage reverse;
                // light brake pressure (1%..15%) holds the car in place without triggering reverse.
                holdAtStop = true;
            }
        }

        const float effectiveThrottle = crankingPulse ? (std::max)(targetThrottle, 0.25f) : targetThrottle;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            g_manualThrottleOut = effectiveThrottle;
            g_manualBrakeOut = targetBrake;
        }
        if (cfg.axes[static_cast<size_t>(Config::AxisRole::Throttle)].axisIndex >= 0) {
            *reinterpret_cast<float*>(in + 0x04) = manualReverse ? targetBrake : effectiveThrottle;
        }
        if (cfg.axes[static_cast<size_t>(Config::AxisRole::Brake)].axisIndex >= 0) {
            *reinterpret_cast<float*>(in + 0x08) = manualReverse ? effectiveThrottle : (holdAtStop ? 0.0f : targetBrake);
        }
        const bool hasHandbrake =
            cfg.axes[static_cast<size_t>(Config::AxisRole::Handbrake)].axisIndex >= 0 ||
            cfg.buttons[static_cast<size_t>(Config::ButtonRole::HandbrakeButton)].buttonIndex >= 0;
        if (holdAtStop) {
            *reinterpret_cast<float*>(in + 0x0C) = 1.0f;
        } else if (hasHandbrake) {
            *reinterpret_cast<float*>(in + 0x0C) = (ws.handbrake > 0.5f) ? 1.0f : 0.0f;
        }
    }

    g_origPlayerInputCtrl(car, inputStruct, flag);
}

void __fastcall HookedWheelSteerA(void* self, float dt) {
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const auto& cfg = Config::ConfigManager::Get();
    const uint64_t now = GetTickCount64();
    const bool hasSteerAxis = cfg.axes[static_cast<size_t>(Config::AxisRole::Steering)].axisIndex >= 0;

    bool isPlayer = false;
    bool isBike = false;
    bool manualActiveNow = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isPlayer = (selfAddr && selfAddr == g_playerSelf && (now - g_playerLastTick) < 300);
        isBike = (g_snap.playerVehicleSelf == selfAddr) && g_snap.isMotorcycle;
        manualActiveNow = g_txCmd.manualActive && !isBike;
    }

    if (isPlayer && !isBike && cfg.enabled && manualActiveNow) {
        // Release Mafia: DE's native stationary auto-brake / park-hold flags when player is off the brakes
        const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
        if (ws.brake < 0.03f && ws.handbrake < 0.5f && IsReadablePtr(selfAddr + 0x9C4, 0x20)) {
            *reinterpret_cast<float*>(selfAddr + 0x9C4) = 0.0f;
            *reinterpret_cast<float*>(selfAddr + 0x9C8) = 0.0f;
            *reinterpret_cast<float*>(selfAddr + 0x9CC) = 0.0f;
            *reinterpret_cast<float*>(selfAddr + 0x9DC) = 0.0f;
            *reinterpret_cast<float*>(selfAddr + 0x9D0) = 0.0f;
            if (IsReadablePtr(selfAddr + 0x1188, 8)) {
                auto* vehFlags = reinterpret_cast<uint64_t*>(selfAddr + 0x1188);
                *vehFlags &= ~1ULL;
                *vehFlags &= ~(1ULL << 13);
                *vehFlags &= ~(1ULL << 21);
                *vehFlags &= ~(1ULL << 29);
            }
        }
    }

    if (isPlayer && !isBike && cfg.enabled && cfg.overrideAutoCountersteer && hasSteerAxis &&
        IsReadablePtr(selfAddr + 0x72B, 1)) {
        const uint8_t savedDirect = *reinterpret_cast<const uint8_t*>(selfAddr + 0x72B);
        *reinterpret_cast<uint8_t*>(selfAddr + 0x72B) = 1;
        g_origWheelSteerA(self, dt);
        *reinterpret_cast<uint8_t*>(selfAddr + 0x72B) = savedDirect;
    } else {
        g_origWheelSteerA(self, dt);
    }

    if (isPlayer && cfg.enabled && manualActiveNow) {
        const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
        if (ws.brake < 0.03f && ws.handbrake < 0.5f && IsReadablePtr(selfAddr + 0x1188, 8)) {
            *reinterpret_cast<uint64_t*>(selfAddr + 0x1188) &= ~1ULL;
        }
    }
}

void __fastcall HookedSteer(void* self, float steer) {
    const uintptr_t retAddr = reinterpret_cast<uintptr_t>(_ReturnAddress());
    const uintptr_t callerRva = (g_moduleBase && retAddr > g_moduleBase) ? (retAddr - g_moduleBase) : 0;
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const uint64_t now = GetTickCount64();

    bool isPlayer = false;
    bool isBike = false;
    float finalSteer = steer;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (selfAddr) {
            if (IsPlayerSteerCallerRva(callerRva)) {
                g_playerSelf = selfAddr;
                g_playerLastTick = now;
                isPlayer = true;
            } else if (selfAddr == g_playerSelf && (now - g_playerLastTick) < 300) {
                isPlayer = true;
            }
            isBike = (g_snap.playerVehicleSelf == selfAddr) && g_snap.isMotorcycle;
        }
    }

    const auto& cfg = Config::ConfigManager::Get();
    const bool wheelSteeringActive =
        isPlayer && !isBike && cfg.enabled && cfg.axes[static_cast<size_t>(Config::AxisRole::Steering)].axisIndex >= 0;

    bool playerInputCtrlStale = !g_playerInputCtrlTarget;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!playerInputCtrlStale && (now - g_lastPlayerInputTick) > 80) {
            playerInputCtrlStale = true;
        }
    }
    if (wheelSteeringActive && playerInputCtrlStale) {
        const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
        finalSteer = std::clamp(ws.steering, -1.0f, 1.0f);
    }

    // Bypass the game's non-linear keyboard/gamepad center-damping curve (self + 0xA80) for the player car
    float savedSteerCurve = 0.0f;
    bool restoredCurve = false;
    if (wheelSteeringActive && IsReadablePtr(selfAddr + 0xA80, sizeof(float))) {
        savedSteerCurve = *reinterpret_cast<const float*>(selfAddr + 0xA80);
        *reinterpret_cast<float*>(selfAddr + 0xA80) = 0.0f;
        restoredCurve = true;
    }

    g_origSteer(self, finalSteer);

    if (restoredCurve) {
        *reinterpret_cast<float*>(selfAddr + 0xA80) = savedSteerCurve;
    }

    if (!selfAddr) return;
    const float processed = IsReadablePtr(selfAddr + 0xA40, sizeof(float))
        ? *reinterpret_cast<const float*>(selfAddr + 0xA40)
        : 0.0f;
    const float speedMps = IsReadablePtr(selfAddr + 0x9A0, sizeof(float))
        ? *reinterpret_cast<const float*>(selfAddr + 0x9A0)
        : 0.0f;

    std::lock_guard<std::mutex> lock(g_mutex);
    ++g_snap.totalCalls;

    if (isPlayer) {
        g_snap.playerActive = true;
        g_snap.playerVehicleSelf = selfAddr;
        UpdatePlayerTelemetry(selfAddr, finalSteer);
    }

    size_t targetIdx = g_snap.entryCount;
    for (size_t i = 0; i < g_snap.entryCount; ++i) {
        if (g_snap.entries[i].self == selfAddr) {
            g_snap.entries[i].callerRva = callerRva;
            g_snap.entries[i].lastInput = finalSteer;
            g_snap.entries[i].processed = processed;
            g_snap.entries[i].speedKmh = speedMps * 3.6f;
            g_snap.entries[i].lastTick = now;
            ++g_snap.entries[i].calls;
            return;
        }
    }
    if (g_snap.entryCount < g_snap.entries.size()) {
        targetIdx = g_snap.entryCount++;
    } else {
        size_t evict = 0;
        for (size_t i = 1; i < g_snap.entries.size(); ++i) {
            if (g_snap.entries[i].self == g_playerSelf) continue;
            if (g_snap.entries[evict].self == g_playerSelf ||
                g_snap.entries[i].lastTick + 500 < now ||
                g_snap.entries[i].calls < g_snap.entries[evict].calls) {
                evict = i;
            }
        }
        targetIdx = evict;
    }

    auto& e = g_snap.entries[targetIdx];
    e.self = selfAddr;
    e.callerRva = callerRva;
    e.lastInput = finalSteer;
    e.processed = processed;
    e.speedKmh = speedMps * 3.6f;
    e.calls = 1;
    e.lastTick = now;
}

void __fastcall HookedThrottle(void* self, float throttle) {
    const uintptr_t retAddr = reinterpret_cast<uintptr_t>(_ReturnAddress());
    const uintptr_t callerRva = (g_moduleBase && retAddr > g_moduleBase) ? (retAddr - g_moduleBase) : 0;
    float finalVal = throttle;
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const auto& cfg = Config::ConfigManager::Get();
    const uint64_t now = GetTickCount64();

    if (selfAddr && selfAddr == g_playerSelf && (now - g_playerLastTick) < 300 && cfg.enabled &&
        cfg.axes[static_cast<size_t>(Config::AxisRole::Throttle)].axisIndex >= 0) {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!g_snap.isMotorcycle) {
            if (g_txCmd.manualActive) {
                finalVal = g_manualThrottleOut;
            } else if (!g_playerInputCtrlTarget || (now - g_lastPlayerInputTick) > 80) {
                const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
                finalVal = (callerRva == 0x25862B8) ? ws.brake : ws.throttle;
            }
        }
        g_snap.appliedThrottle = finalVal;
    }

    g_origThrottle(self, finalVal);
}

void __fastcall HookedBrake(void* self, float brake, uint8_t unk) {
    float finalVal = brake;
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const auto& cfg = Config::ConfigManager::Get();
    const uint64_t now = GetTickCount64();

    if (selfAddr && selfAddr == g_playerSelf && (now - g_playerLastTick) < 300 && cfg.enabled &&
        cfg.axes[static_cast<size_t>(Config::AxisRole::Brake)].axisIndex >= 0) {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!g_snap.isMotorcycle) {
            if (g_txCmd.manualActive) {
                finalVal = g_manualBrakeOut;
            } else if (!g_playerInputCtrlTarget || (now - g_lastPlayerInputTick) > 80) {
                const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
                finalVal = (g_snap.currentGear < 0) ? ws.throttle : ws.brake;
            }
        }
        g_snap.appliedBrake = finalVal;
    }

    g_origBrake(self, finalVal, unk);
}

void __fastcall HookedHandbrake(void* self, uint8_t on) {
    uint8_t finalVal = on;
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const auto& cfg = Config::ConfigManager::Get();

    const bool hasHandbrake =
        cfg.axes[static_cast<size_t>(Config::AxisRole::Handbrake)].axisIndex >= 0 ||
        cfg.buttons[static_cast<size_t>(Config::ButtonRole::HandbrakeButton)].buttonIndex >= 0;

    bool isBike = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isBike = (g_snap.playerVehicleSelf == selfAddr) && g_snap.isMotorcycle;
    }

    if (!g_playerInputCtrlTarget && !isBike && selfAddr && selfAddr == g_playerSelf && cfg.enabled && hasHandbrake) {
        const auto ws = Input::DirectInputWheel::Instance().GetLastStateSnapshot();
        if (ws.handbrake > 0.5f) {
            finalVal = 1;
        }
    }

    g_origHandbrake(self, finalVal);
}

bool __fastcall HookedMotorSetGear(void* motor, int gear) {
    const uintptr_t motorAddr = reinterpret_cast<uintptr_t>(motor);
    const auto& cfg = Config::ConfigManager::Get();
    bool blockAutoShift = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (cfg.enabled && g_txCmd.manualActive && motorAddr && motorAddr == g_playerMotor && !t_allowGearChange) {
            blockAutoShift = true;
        }
    }
    if (blockAutoShift) {
        return true;
    }
    return g_origMotorSetGear(motor, gear);
}

float __fastcall HookedMotorUpdate(void* motor, float dt, float throttle, float wheelOmega, uint8_t flag) {
    const uintptr_t motorAddr = reinterpret_cast<uintptr_t>(motor);
    const auto& cfg = Config::ConfigManager::Get();
    TransmissionCommand cmd{};
    uintptr_t playerCar = 0;
    bool isPlayerMotor = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isPlayerMotor = (cfg.enabled && motorAddr && motorAddr == g_playerMotor && g_txCmd.manualActive);
        cmd = g_txCmd;
        playerCar = (g_snap.playerVehicleSelf > 0xF8) ? (g_snap.playerVehicleSelf - 0xF8) : 0;
    }

    if (!isPlayerMotor) {
        return g_origMotorUpdate(motor, dt, throttle, wheelOmega, flag);
    }

    if (g_origMotorSetGear && IsReadablePtr(motorAddr + 0x1A0, 4)) {
        const int g1 = *reinterpret_cast<const int*>(motorAddr + 0xB8);
        const int g2 = *reinterpret_cast<const int*>(motorAddr + 0x19C);
        const int curGear = g1 - g2;
        if (curGear != cmd.targetGear) {
            t_allowGearChange = true;
            g_origMotorSetGear(motor, cmd.targetGear);
            t_allowGearChange = false;
        }
    }

    const float motorThrottle = (cmd.targetGear == 0 || cmd.clutchRatio <= 0.001f) ? 0.0f : throttle;
    g_origMotorUpdate(motor, dt, motorThrottle, wheelOmega, flag);

    // Directly drive native SI angular velocity (rad/s) for tachometer, exhaust & audio pitch
    if (IsReadablePtr(motorAddr + 0x14, 4)) {
        *reinterpret_cast<float*>(motorAddr + 0x14) = cmd.engineAv;
    }

    const float torqueOut = (cmd.targetGear != 0 && cmd.clutchRatio > 0.001f) ? cmd.clutchTorqueNm : 0.0f;
    if (IsReadablePtr(motorAddr + 0x208, 4)) {
        *reinterpret_cast<float*>(motorAddr + 0x208) = torqueOut;
    }

    // Edge-triggered engineOn control per vehicle: never kill a newly entered parked car's entry sequence
    if (playerCar && IsReadablePtr(playerCar + 0x1280, 4)) {
        auto* flags = reinterpret_cast<uint32_t*>(playerCar + 0x1280);
        auto* motorFlags = IsReadablePtr(motorAddr + 0x98, 4) ? reinterpret_cast<uint32_t*>(motorAddr + 0x98) : nullptr;
        if (g_stalledCarAddr && g_stalledCarAddr != playerCar) {
            g_stalledCarAddr = 0;
        }
        if (cmd.stalled) {
            if ((*flags & 4u) != 0) {
                *flags &= ~4u;
                g_stalledCarAddr = playerCar;
            }
            if (motorFlags && (*motorFlags & 0x80u) != 0) {
                *motorFlags &= ~0x80u;
                g_stalledCarAddr = playerCar;
            }
        } else if (g_stalledCarAddr == playerCar) {
            *flags |= 4u;
            if (motorFlags) {
                *motorFlags |= 0x80u;
            }
            g_stalledCarAddr = 0;
        }
    }

    return torqueOut;
}

float __fastcall HookedMotorDriveTorque(void* motor, float engineTorque) {
    const uintptr_t motorAddr = reinterpret_cast<uintptr_t>(motor);
    const auto& cfg = Config::ConfigManager::Get();
    TransmissionCommand cmd{};
    bool isPlayerMotor = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isPlayerMotor = (cfg.enabled && motorAddr && motorAddr == g_playerMotor && g_txCmd.manualActive);
        cmd = g_txCmd;
    }

    if (!isPlayerMotor) {
        return g_origMotorDriveTorque(motor, engineTorque);
    }
    ++g_dbgDriveCalls;

    if (cmd.targetGear == 0 || cmd.clutchRatio <= 0.001f) {
        return 0.0f;
    }

    if (IsReadablePtr(motorAddr + 0x1A0, 4)) {
        const int gRaw = *reinterpret_cast<const int*>(motorAddr + 0xB8);
        const int diffIdx = *reinterpret_cast<const int*>(motorAddr + 0xA0);
        if (gRaw >= 0 && gRaw < 10 && diffIdx >= 0 && diffIdx < 4 &&
            IsReadablePtr(motorAddr + 0xC0 + static_cast<size_t>(gRaw) * 20, 4)) {
            const float finalDrive = *reinterpret_cast<const float*>(motorAddr + 0xA4 + static_cast<size_t>(diffIdx) * 4);
            const float gearRatio = *reinterpret_cast<const float*>(motorAddr + 0xC0 + static_cast<size_t>(gRaw) * 20);
            // Direct BeamNG torsional clutch torque (Nm) * finalDrive * signed native gearRatio
            return cmd.clutchTorqueNm * finalDrive * gearRatio;
        }
    }
    return 0.0f;
}

float __fastcall HookedMotorWheelTorque(void* motor) {
    const uintptr_t motorAddr = reinterpret_cast<uintptr_t>(motor);
    const auto& cfg = Config::ConfigManager::Get();
    TransmissionCommand cmd{};
    bool isPlayerMotor = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isPlayerMotor = (cfg.enabled && motorAddr && motorAddr == g_playerMotor && g_txCmd.manualActive);
        cmd = g_txCmd;
    }

    if (!isPlayerMotor) {
        return g_origMotorWheelTorque(motor);
    }
    ++g_dbgWheelTqCalls;
    if (cmd.targetGear == 0 || cmd.clutchRatio <= 0.001f) {
        return 0.0f;
    }
    // 0x1BDD3A0 returns reflected engine inertia J * (diff * gear)^2 for 0x1C32DB7;
    // scaling by clutchRatio keeps real coupled wheel inertia (preventing runaway wheelspin) while releasing it when clutched-in.
    return g_origMotorWheelTorque(motor) * cmd.clutchRatio;
}

void __fastcall HookedMotorClutchRamp(void* motor, float targetClutch, float dt) {
    const uintptr_t motorAddr = reinterpret_cast<uintptr_t>(motor);
    const auto& cfg = Config::ConfigManager::Get();
    TransmissionCommand cmd{};
    bool isPlayerMotor = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        isPlayerMotor = (cfg.enabled && motorAddr && motorAddr == g_playerMotor && g_txCmd.manualActive);
        cmd = g_txCmd;
    }

    if (!isPlayerMotor) {
        g_origMotorClutchRamp(motor, targetClutch, dt);
        return;
    }

    if (IsReadablePtr(motorAddr + 0x14, 4)) {
        *reinterpret_cast<float*>(motorAddr + 0x14) = cmd.engineAv;
    }
    if (IsReadablePtr(motorAddr + 0x78, 0x20)) {
        const float r = std::clamp(cmd.clutchRatio, 0.0f, 1.0f);
        const bool connected = (r > 0.02f && cmd.targetGear != 0);
        const float maxClutchTq = *reinterpret_cast<const float*>(motorAddr + 0x8C);
        *reinterpret_cast<float*>(motorAddr + 0x84) = connected ? r : 0.0f;
        *reinterpret_cast<float*>(motorAddr + 0x7C) = connected ? r : 0.0f;
        *reinterpret_cast<float*>(motorAddr + 0x88) = connected ? r : 0.0f;
        *reinterpret_cast<float*>(motorAddr + 0x90) = connected ? (std::max)(maxClutchTq * r, std::abs(cmd.clutchTorqueNm)) : 0.0f;
        *reinterpret_cast<uint8_t*>(motorAddr + 0x78) = connected ? 1 : 0;
    }
}

float __fastcall HookedWheelHoldImpulse(void* self, float val1, float val2) {
    const uintptr_t selfAddr = reinterpret_cast<uintptr_t>(self);
    const uintptr_t retAddr = reinterpret_cast<uintptr_t>(_ReturnAddress());
    const uintptr_t callerRva = (g_moduleBase && retAddr > g_moduleBase) ? (retAddr - g_moduleBase) : 0;
    const auto& cfg = Config::ConfigManager::Get();
    bool skipStationaryHold = false;
    bool preservePlayerBrake = false;
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        const bool isAutoBrakeSite =
            (callerRva == 0x1C317A3 || callerRva == 0x1C31915 ||
             callerRva == 0x1C31A8B || callerRva == 0x1C31B32);
        if (cfg.enabled && g_txCmd.manualActive && selfAddr && selfAddr == g_playerSelf && isAutoBrakeSite) {
            skipStationaryHold = true;
            // 0x1C317A3 overwrites [self+0x9C4] unconditionally instead of taking max(); keep player's brake pedal
            preservePlayerBrake = (callerRva == 0x1C317A3);
        }
    }
    if (skipStationaryHold) {
        ++g_dbgHoldSkipped;
        if (preservePlayerBrake && IsReadablePtr(selfAddr + 0x9C8, 4)) {
            return std::clamp(*reinterpret_cast<const float*>(selfAddr + 0x9C8), 0.0f, 1.0f);
        }
        return 0.0f;
    }
    return g_origWheelHoldImpulse(self, val1, val2);
}

template <typename Fn>
bool HookPattern(const char* name, const int* pat, size_t len, void* detour, Fn& origOut, void*& targetOut) {
    const uintptr_t addr = ScanUnique(name, pat, len);
    if (!addr) return false;
    targetOut = reinterpret_cast<void*>(addr);
    if (MH_CreateHook(targetOut, detour, reinterpret_cast<void**>(&origOut)) != MH_OK ||
        MH_EnableHook(targetOut) != MH_OK) {
        Core::Logger::Error("MH_CreateHook/Enable failed for %s.", name);
        targetOut = nullptr;
        return false;
    }
    return true;
}

} // namespace

bool CarSteerProbe::Initialize() {
    g_moduleBase = reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));

    std::lock_guard<std::mutex> lock(g_mutex);
    g_snap.steerHooked = HookPattern("SetSteer", kSteerPattern, sizeof(kSteerPattern) / sizeof(int),
                                     reinterpret_cast<void*>(&HookedSteer), g_origSteer, g_steerTarget);
    g_snap.throttleHooked = HookPattern("SetThrottle", kThrottlePattern, sizeof(kThrottlePattern) / sizeof(int),
                                        reinterpret_cast<void*>(&HookedThrottle), g_origThrottle, g_throttleTarget);
    g_snap.brakeHooked = HookPattern("SetBrake", kBrakePattern, sizeof(kBrakePattern) / sizeof(int),
                                     reinterpret_cast<void*>(&HookedBrake), g_origBrake, g_brakeTarget);
    g_snap.handbrakeHooked = HookPattern("SetHandbrake", kHandbrakePattern, sizeof(kHandbrakePattern) / sizeof(int),
                                         reinterpret_cast<void*>(&HookedHandbrake), g_origHandbrake, g_handbrakeTarget);
    g_snap.playerInputHooked = HookPattern("PlayerInputCtrl", kPlayerInputCtrlPattern, sizeof(kPlayerInputCtrlPattern) / sizeof(int),
                                           reinterpret_cast<void*>(&HookedPlayerInputCtrl), g_origPlayerInputCtrl, g_playerInputCtrlTarget);
    g_snap.directSteerHooked = HookPattern("WheelSteerA", kWheelSteerAPattern, sizeof(kWheelSteerAPattern) / sizeof(int),
                                           reinterpret_cast<void*>(&HookedWheelSteerA), g_origWheelSteerA, g_wheelSteerATarget);
    g_snap.vibrationHooked = HookPattern("SetVibration", kSetVibrationPattern, sizeof(kSetVibrationPattern) / sizeof(int),
                                         reinterpret_cast<void*>(&HookedSetVibration), g_origSetVibration, g_setVibrationTarget);
    const bool mSetGear = HookPattern("MotorSetGear", kMotorSetGearPattern, sizeof(kMotorSetGearPattern) / sizeof(int),
                                      reinterpret_cast<void*>(&HookedMotorSetGear), g_origMotorSetGear, g_motorSetGearTarget);
    const bool mUpdate = HookPattern("MotorUpdate", kMotorUpdatePattern, sizeof(kMotorUpdatePattern) / sizeof(int),
                                     reinterpret_cast<void*>(&HookedMotorUpdate), g_origMotorUpdate, g_motorUpdateTarget);
    const bool mTorque = HookPattern("MotorDriveTq", kMotorDriveTorquePattern, sizeof(kMotorDriveTorquePattern) / sizeof(int),
                                     reinterpret_cast<void*>(&HookedMotorDriveTorque), g_origMotorDriveTorque, g_motorDriveTorqueTarget);
    const bool mWheelTq = HookPattern("MotorWheelTq", kMotorWheelTorquePattern, sizeof(kMotorWheelTorquePattern) / sizeof(int),
                                       reinterpret_cast<void*>(&HookedMotorWheelTorque), g_origMotorWheelTorque, g_motorWheelTorqueTarget);
    const bool mClutch = HookPattern("MotorClutch", kMotorClutchRampPattern, sizeof(kMotorClutchRampPattern) / sizeof(int),
                                     reinterpret_cast<void*>(&HookedMotorClutchRamp), g_origMotorClutchRamp, g_motorClutchRampTarget);
    const bool wHold = HookPattern("WheelHoldImp", kWheelHoldImpulsePattern, sizeof(kWheelHoldImpulsePattern) / sizeof(int),
                                   reinterpret_cast<void*>(&HookedWheelHoldImpulse), g_origWheelHoldImpulse, g_wheelHoldImpulseTarget);
    g_snap.motorHooksReady = (mSetGear && mUpdate && mTorque && mWheelTq && mClutch && wHold);

    return g_snap.steerHooked;
}

void CarSteerProbe::Shutdown() {
    auto unhook = [](void*& t) {
        if (t) {
            MH_DisableHook(t);
            MH_RemoveHook(t);
            t = nullptr;
        }
    };
    unhook(g_steerTarget);
    unhook(g_throttleTarget);
    unhook(g_brakeTarget);
    unhook(g_handbrakeTarget);
    unhook(g_playerInputCtrlTarget);
    unhook(g_wheelSteerATarget);
    unhook(g_setVibrationTarget);
    unhook(g_motorSetGearTarget);
    unhook(g_motorUpdateTarget);
    unhook(g_motorDriveTorqueTarget);
    unhook(g_motorWheelTorqueTarget);
    unhook(g_motorClutchRampTarget);
    unhook(g_wheelHoldImpulseTarget);
}

SteerProbeSnapshot CarSteerProbe::GetSnapshot() {
    std::lock_guard<std::mutex> lock(g_mutex);
    SteerProbeSnapshot copy = g_snap;
    if (GetTickCount64() - g_playerLastTick > 300) {
        copy.playerActive = false;
    }
    return copy;
}

void CarSteerProbe::SetTransmissionCommand(const TransmissionCommand& cmd) {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_txCmd = cmd;
}

} // namespace MafiaWheel::Game
