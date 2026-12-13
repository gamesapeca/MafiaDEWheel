#define WIN32_LEAN_AND_MEAN
#include <Windows.h>
#include <mmsystem.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <MinHook.h>

#include "config/Config.hpp"
#include "core/Logger.hpp"
#include "game/CarSteerProbe.hpp"
#include "game/HavokVehicleBridge.hpp"
#include "game/VehicleScanner.hpp"
#include "input/DirectInputWheel.hpp"
#include "sim/FfbEngine.hpp"
#include "sim/TransmissionSim.hpp"
#include "ui/Dx11Overlay.hpp"
#include "ui/NativeOptionsMenu.hpp"

namespace {

std::atomic<bool> g_running{false};
std::thread g_worker;

FILE* OpenTelemetryFile() {
    wchar_t base[MAX_PATH]{};
    if (!GetEnvironmentVariableW(L"LOCALAPPDATA", base, MAX_PATH)) return nullptr;
    std::wstring dir = std::wstring(base) + L"\\MafiaDEWheel";
    CreateDirectoryW(dir.c_str(), nullptr);
    SYSTEMTIME st{};
    GetLocalTime(&st);
    wchar_t name[96]{};
    swprintf_s(name, L"\\telemetry_%04d%02d%02d_%02d%02d%02d.csv",
               st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
    FILE* f = nullptr;
    _wfopen_s(&f, (dir + name).c_str(), L"w");
    if (f) {
        fputs("t_ms,speed_kmh,v_fwd,v_lat,vel_y,slip_deg,steer,throttle,brake,clutch,gear,rpm,"
              "clutch_ratio,clutch_tq,stalled,judder,"
              "load_fl,load_fr,comp_l,comp_r,omega_f,omega_r,rumble_low,rumble_high,steer_max_rad,"
              "ffb_const,ffb_sine,sine_hz,ffb_damper\n", f);
    }
    return f;
}

struct PendingKeyTap {
    WORD vk = 0;
    WORD scanCode = 0;
    bool prevPressed = false;
    bool holding = false;
    std::chrono::steady_clock::time_point releaseAt{};

    void Update(bool currentPressed, std::chrono::steady_clock::time_point now) {
        if (currentPressed && !prevPressed && !holding) {
            INPUT down{};
            down.type = INPUT_KEYBOARD;
            down.ki.wVk = vk;
            down.ki.wScan = scanCode;
            down.ki.dwFlags = KEYEVENTF_SCANCODE;
            SendInput(1, &down, sizeof(INPUT));
            holding = true;
            releaseAt = now + std::chrono::milliseconds(50);
        }
        if (holding && now >= releaseAt) {
            INPUT up{};
            up.type = INPUT_KEYBOARD;
            up.ki.wVk = vk;
            up.ki.wScan = scanCode;
            up.ki.dwFlags = KEYEVENTF_SCANCODE | KEYEVENTF_KEYUP;
            SendInput(1, &up, sizeof(INPUT));
            holding = false;
        }
        prevPressed = currentPressed;
    }

    void ResetEdge(bool currentPressed, std::chrono::steady_clock::time_point now) {
        if (holding && now >= releaseAt) {
            INPUT up{};
            up.type = INPUT_KEYBOARD;
            up.ki.wVk = vk;
            up.ki.wScan = scanCode;
            up.ki.dwFlags = KEYEVENTF_SCANCODE | KEYEVENTF_KEYUP;
            SendInput(1, &up, sizeof(INPUT));
            holding = false;
        }
        prevPressed = currentPressed;
    }
};

void ModLoop() {
    MafiaWheel::Core::Logger::Info("Mod worker thread started.");

    if (MH_Initialize() != MH_OK) {
        MafiaWheel::Core::Logger::Error("MH_Initialize failed.");
        return;
    }

    // Install Scaleform menu hooks immediately so early GFX loads are never missed
    MafiaWheel::UI::NativeOptionsMenu::Initialize();

    Sleep(1500);
    MafiaWheel::Game::VehicleScanner::Initialize();
    MafiaWheel::Game::HavokVehicleBridge::Initialize();
    MafiaWheel::Game::CarSteerProbe::Initialize();
    MafiaWheel::UI::Dx11Overlay::Initialize();

    auto& wheel = MafiaWheel::Input::DirectInputWheel::Instance();
    MafiaWheel::Input::WheelInputState input{};
    MafiaWheel::Sim::FfbEngine ffbEngine;
    MafiaWheel::Sim::TransmissionSim txSim;
    auto lastTick = std::chrono::steady_clock::now();
    PendingKeyTap tapLimiter{'L', 0x26};
    FILE* teleFile = nullptr;
    unsigned long long teleLines = 0;
    PendingKeyTap tapCamera{'C', 0x2E};
    PendingKeyTap tapLookBack{'B', 0x30};

    timeBeginPeriod(1);
    while (g_running.load(std::memory_order_relaxed)) {
        const auto now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(now - lastTick).count();
        lastTick = now;

        if (wheel.IsInitialized()) {
            wheel.Poll(input);
            const auto car = MafiaWheel::Game::CarSteerProbe::GetSnapshot();
            const auto& cfg = MafiaWheel::Config::ConfigManager::Get();

            txSim.Update(dt, input, car, cfg);
            const auto& txState = txSim.State();
            MafiaWheel::Game::TransmissionCommand txCmd{};
            txCmd.manualActive = txState.active;
            txCmd.targetGear = txState.gear;
            txCmd.clutchRatio = txState.clutchRatio;
            txCmd.clutchTorqueNm = txState.clutchTorqueNm;
            txCmd.engineAv = txState.engineAv;
            txCmd.rpmNorm = txState.rpmNorm;
            txCmd.judderIntensity = txState.judderIntensity;
            txCmd.grindIntensity = txState.grindIntensity;
            txCmd.ignitionOn = txState.ignitionOn;
            txCmd.stalled = txState.stalled;
            txCmd.cranking = txState.cranking;
            txCmd.grinding = txState.grinding;
            MafiaWheel::Game::CarSteerProbe::SetTransmissionCommand(txCmd);

            if (car.playerActive && !MafiaWheel::UI::Dx11Overlay::IsOpen()) {
                tapLimiter.Update(input.speedLimiter, now);  // L = Speed Limiter
                tapCamera.Update(input.cameraToggle, now);   // C = Camera Toggle
                tapLookBack.Update(input.lookBack, now);     // B = Look Back
            } else {
                tapLimiter.ResetEdge(input.speedLimiter, now);
                tapCamera.ResetEdge(input.cameraToggle, now);
                tapLookBack.ResetEdge(input.lookBack, now);
            }

            const bool overlayOpen = MafiaWheel::UI::Dx11Overlay::IsOpen();
            if (overlayOpen) {
                ffbEngine.NotifyPauseOrInterruption();
            }
            const auto ffb = overlayOpen
                ? MafiaWheel::Input::FfbForces{}
                : ffbEngine.Compute(dt, input, car, cfg);
            wheel.ApplyFfb(ffb);

            static ULONGLONG s_lastFfbDbg = 0;
            static bool s_wasPlayerActive = false;
            static ULONGLONG s_lastActiveTick = 0;
            static bool s_loggedInactive = false;
            const ULONGLONG nowTick = GetTickCount64();
            if (car.playerActive) {
                if (s_loggedInactive) {
                    MafiaWheel::Core::Logger::Info("Player vehicle control resumed (self=0x%llX, spd=%.1f).",
                                                   static_cast<unsigned long long>(car.playerVehicleSelf), car.speedKmh);
                }
                s_wasPlayerActive = true;
                s_lastActiveTick = nowTick;
                s_loggedInactive = false;
            } else if (s_wasPlayerActive && !s_loggedInactive && (nowTick - s_lastActiveTick) >= 1200) {
                s_loggedInactive = true;
                MafiaWheel::Core::Logger::Info(
                    "Player vehicle control inactive (>1200ms). lastSelf=0x%llX entries=%zu steer=%.3f ov=%d",
                    static_cast<unsigned long long>(car.playerVehicleSelf),
                    car.entryCount, input.steering, overlayOpen ? 1 : 0);
                for (size_t ei = 0; ei < car.entryCount; ++ei) {
                    const auto& e = car.entries[ei];
                    if ((nowTick - static_cast<ULONGLONG>(e.lastTick)) < 2500) {
                        MafiaWheel::Core::Logger::Info(
                            "  entry[%zu]: self=0x%llX rva=0x%llX spd=%.1f in=%.3f calls=%u age=%llums",
                            ei,
                            static_cast<unsigned long long>(e.self),
                            static_cast<unsigned long long>(e.callerRva),
                            e.speedKmh, e.lastInput, e.calls,
                            static_cast<unsigned long long>(nowTick - static_cast<ULONGLONG>(e.lastTick)));
                    }
                }
            }
            if (car.playerActive && !overlayOpen && (nowTick - s_lastFfbDbg) >= 2000) {
                s_lastFfbDbg = nowTick;
                const auto applied = wheel.GetLastFfbSnapshot();
                MafiaWheel::Core::Logger::Info(
                    "FFBDBG: pre=%.3f post=%.3f dmp=%.3f st=%.3f spd=%.1f vF=%.1f vL=%.1f | gnd=%d/%d fwd=%d ld=%.0f/%.0f cmp=%.2f/%.2f stMax=%.3f hG=%d grd=%d",
                    applied.rawPreClip, applied.outputPostClip, applied.damper, input.steering,
                    car.speedKmh, car.vForward, car.vLateral,
                    car.frontLeftOnGround ? 1 : 0, car.frontRightOnGround ? 1 : 0,
                    car.isFrontWheelDrive ? 1 : 0,
                    car.frontLeftLoad, car.frontRightLoad, car.frontLeftComp, car.frontRightComp,
                    car.steerAngleMaxLo, input.hShifterGear, txState.grinding ? 1 : 0);
            }

            if (cfg.recordTelemetry && car.playerActive) {
                if (!teleFile) { teleFile = OpenTelemetryFile(); teleLines = 0; }
                if (teleFile) {
                    fprintf(teleFile,
                            "%llu,%.2f,%.3f,%.3f,%.3f,%.2f,%.4f,%.3f,%.3f,%.3f,%d,%.3f,"
                            "%.3f,%.1f,%d,%.3f,"
                            "%.0f,%.0f,%.4f,%.4f,%.2f,%.2f,%.3f,%.3f,%.3f,"
                            "%.4f,%.4f,%.1f,%.3f\n",
                            static_cast<unsigned long long>(GetTickCount64()),
                            car.speedKmh, car.vForward, car.vLateral, car.vVertical, car.slipAngleRad * 57.29578f,
                            input.steering, input.throttle, input.brake, input.clutch,
                            car.manualActive ? car.simGear : car.currentGear,
                            car.manualActive ? car.simRpmNorm : car.engineRpmNorm,
                            car.simClutchRatio, car.simClutchTorqueNm, car.simStalled ? 1 : 0, car.simJudder,
                            car.frontLeftLoad, car.frontRightLoad, car.frontLeftComp, car.frontRightComp,
                            car.frontWheelOmega, car.rearWheelOmega, car.gameRumbleLow, car.gameRumbleHigh,
                            car.steerAngleMaxLo,
                            ffb.constantForce, ffb.surfaceRumble, ffb.rumbleFreqHz, ffb.damper);
                    if (++teleLines % 250 == 0) fflush(teleFile);
                }
            } else if (teleFile) {
                fclose(teleFile);
                teleFile = nullptr;
            }
        }
        const int sleepUs = MafiaWheel::Config::ConfigManager::Get().adaptiveUsbRate
            ? wheel.GetRecommendedSleepUs()
            : 4000;
        std::this_thread::sleep_for(std::chrono::microseconds(sleepUs));
    }
    timeEndPeriod(1);
    if (teleFile) { fclose(teleFile); teleFile = nullptr; }

    wheel.Shutdown();
    MafiaWheel::Game::CarSteerProbe::Shutdown();
    MafiaWheel::Game::HavokVehicleBridge::Shutdown();
    MafiaWheel::UI::Dx11Overlay::Shutdown();
    MafiaWheel::UI::NativeOptionsMenu::Shutdown();
    MH_Uninitialize();
    MafiaWheel::Core::Logger::Info("Mod worker thread stopped cleanly.");
}

} // namespace

BOOL APIENTRY DllMain(HMODULE hModule, DWORD ulReasonForCall, LPVOID /*lpReserved*/) {
    if (ulReasonForCall == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(hModule);
        MafiaWheel::Core::Logger::Initialize(hModule);
        MafiaWheel::Config::ConfigManager::Initialize(hModule);
        MafiaWheel::Core::Logger::Info("MafiaDEWheel.asi attached.");
        g_running.store(true, std::memory_order_relaxed);
        g_worker = std::thread(ModLoop);
    } else if (ulReasonForCall == DLL_PROCESS_DETACH) {
        g_running.store(false, std::memory_order_relaxed);
        if (g_worker.joinable()) {
            g_worker.join();
        }
        MafiaWheel::Core::Logger::Shutdown();
    }
    return TRUE;
}
