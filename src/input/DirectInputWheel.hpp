#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <Windows.h>

#define DIRECTINPUT_VERSION 0x0800
#include <dinput.h>
#include <array>
#include <mutex>
#include <string>
#include <vector>

#include "config/Config.hpp"

namespace MafiaWheel::Input {

struct DeviceInfo {
    std::string name;
    std::string guidStr;
    GUID guid{};
    bool hasFfb = false;
    bool isGamepad = false;
    std::array<int, 8> rawAxes{};
    std::array<bool, 132> buttons{}; // 0..127 = standard buttons, 128..131 = D-Pad (Up/Right/Down/Left)
};

struct WheelInputState {
    float steering = 0.0f;   // -1.0 (left) to +1.0 (right)
    float throttle = 0.0f;   // 0.0 to 1.0
    float brake = 0.0f;      // 0.0 to 1.0
    float clutch = 0.0f;     // 0.0 (released) to 1.0 (pressed)
    float handbrake = 0.0f;  // 0.0 to 1.0
    int hShifterGear = 0;    // -1 = Reverse, 0 = Neutral, 1..6 = Forward
    bool shiftUp = false;
    bool shiftDown = false;
    bool speedLimiter = false;
    bool cameraToggle = false;
    bool lookLeft = false;
    bool lookRight = false;
    bool lookBack = false;
    bool ignition = false;
};

struct FfbForces {
    float constantForce = 0.0f; // -1.0 to +1.0 (SAT / alignment / impacts / soft-lock)
    float damper = 0.0f;        // 0.0 to 1.0 (mechanical damping / stationary friction)
    float spring = 0.0f;        // 0.0 to 1.0
    float surfaceRumble = 0.0f; // 0.0 to 1.0 (magnitude for GUID_Sine periodic effect)
    float rumbleFreqHz = 24.0f; // frequency in Hz for GUID_Sine
    float rawPreClip = 0.0f;    // diagnostic pre-tanh
    float outputPostClip = 0.0f;// diagnostic post-tanh
};

class DirectInputWheel {
public:
    static DirectInputWheel& Instance();

    bool Initialize(HWND hwnd);
    void Shutdown();
    bool IsInitialized() const { return m_initialized; }
    void RefreshDevices();

    bool Poll(WheelInputState& outState);
    void ApplyFfb(const FfbForces& forces);
    void SetFfbDevice(const std::string& guidStr, HWND hwnd);

    // Interactive binding helpers for overlay
    void BeginAxisCapture(Config::AxisRole role);
    void BeginButtonCapture(Config::ButtonRole role);
    void CancelCapture();
    bool IsCapturingAxis(Config::AxisRole* outRole = nullptr) const;
    bool IsCapturingButton(Config::ButtonRole* outRole = nullptr) const;

    std::vector<DeviceInfo> GetDevicesSnapshot() const;
    WheelInputState GetLastStateSnapshot() const;
    FfbForces GetLastFfbSnapshot() const;
    void SetManualTestForce(float force, float damper, int durationMs);

    bool ReloadLut();
    bool IsLutLoaded() const;
    int GetAdaptiveFfbHz() const;
    float GetFfbSendMs() const;
    int GetRecommendedSleepUs() const;

    static float EvaluateAxisCurve(int raw, const Config::AxisBinding& binding, bool bipolar);

private:
    DirectInputWheel() = default;
    ~DirectInputWheel();

    struct OpenDevice {
        DeviceInfo info;
        IDirectInputDevice8W* device = nullptr;
        bool ffbAcquired = false;
    };

    void ReleaseDevices();
    void RefreshDevicesUnlocked();
    bool SetupFfbEffects(OpenDevice& dev, HWND hwnd);
    void ProcessCaptures();
    bool ReloadLutUnlocked();
    int ReadAxisValue(const std::string& guidStr, int axisIdx) const;
    bool ReadButtonValue(const std::string& guidStr, int btnIdx) const;

    static BOOL CALLBACK EnumDevicesCallback(const DIDEVICEINSTANCEW* instance, void* context);

    mutable std::mutex m_mutex;
    IDirectInput8W* m_di = nullptr;
    HWND m_hwnd = nullptr;
    std::vector<OpenDevice> m_devices;
    IDirectInputDevice8W* m_ffbDevice = nullptr;
    IDirectInputEffect* m_constantEffect = nullptr;
    IDirectInputEffect* m_damperEffect = nullptr;
    IDirectInputEffect* m_springEffect = nullptr;
    IDirectInputEffect* m_sineEffect = nullptr;

    bool m_initialized = false;
    WheelInputState m_lastState{};
    FfbForces m_lastFfb{};
    ULONGLONG m_pollFailSinceTick = 0;
    ULONGLONG m_lastPollWarnTick = 0;

    // Capture state
    bool m_capturingAxis = false;
    Config::AxisRole m_captureAxisRole = Config::AxisRole::Steering;
    std::vector<std::array<int, 8>> m_captureAxisBaseline;

    bool m_capturingButton = false;
    Config::ButtonRole m_captureButtonRole = Config::ButtonRole::Gear1;

    // Manual FFB test pulse
    float m_testForce = 0.0f;
    float m_testDamper = 0.0f;
    ULONGLONG m_testUntilTick = 0;
    LONG m_lastDamperCoef = -1;
    LONG m_lastSpringCoef = -1;
    DWORD m_lastSineMag = 0xFFFFFFFFu;
    DWORD m_lastSinePeriod = 0xFFFFFFFFu;

    // Adaptive USB FFB rate (BeamNG hardwareInput.lua / hydros.lua)
    int m_hwMaxFfbHz = 400;
    float m_ffbSendMsSmooth = 1.5f;
    int m_adaptiveFfbHz = 250;

    // Multi-point monotonic LUT curve (BeamNG hydros.lua:143-201)
    std::vector<std::pair<float, float>> m_lutPoints;
    bool m_lutLoaded = false;
    bool m_ffbNeedsRestart = false;
};

} // namespace MafiaWheel::Input
