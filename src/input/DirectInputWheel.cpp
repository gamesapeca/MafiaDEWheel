#include "DirectInputWheel.hpp"
#include "core/Logger.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace MafiaWheel::Input {

namespace {

std::string GuidToString(const GUID& g) {
    char buf[64]{};
    std::snprintf(buf, sizeof(buf), "{%08lX-%04X-%04X-%02X%02X-%02X%02X%02X%02X%02X%02X}",
                  g.Data1, g.Data2, g.Data3,
                  g.Data4[0], g.Data4[1], g.Data4[2], g.Data4[3],
                  g.Data4[4], g.Data4[5], g.Data4[6], g.Data4[7]);
    return std::string(buf);
}

std::string WideToUtf8(const wchar_t* ws) {
    if (!ws) return {};
    char buf[256]{};
    WideCharToMultiByte(CP_UTF8, 0, ws, -1, buf, sizeof(buf), nullptr, nullptr);
    return std::string(buf);
}

bool LooksLikeGamepad(const std::string& name) {
    std::string lower = name;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return lower.find("xbox") != std::string::npos ||
           lower.find("xinput") != std::string::npos ||
           lower.find("dualsense") != std::string::npos ||
           lower.find("dualshock") != std::string::npos ||
           lower.find("wireless controller") != std::string::npos;
}

} // namespace

DirectInputWheel& DirectInputWheel::Instance() {
    static DirectInputWheel inst;
    return inst;
}

DirectInputWheel::~DirectInputWheel() {
    Shutdown();
}

bool DirectInputWheel::Initialize(HWND hwnd) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_initialized) {
        if (hwnd && !m_hwnd) {
            m_hwnd = hwnd;
        }
        return true;
    }

    m_hwnd = hwnd;
    if (FAILED(DirectInput8Create(GetModuleHandleW(nullptr), DIRECTINPUT_VERSION, IID_IDirectInput8W,
                                  reinterpret_cast<void**>(&m_di), nullptr))) {
        Core::Logger::Error("DirectInput8Create failed.");
        return false;
    }

    m_initialized = true;
    ReloadLutUnlocked();
    Core::Logger::Info("DirectInput8 initialized.");
    return true;
}

void DirectInputWheel::ReleaseDevices() {
    if (m_constantEffect) {
        m_constantEffect->Stop();
        m_constantEffect->Release();
        m_constantEffect = nullptr;
    }
    if (m_damperEffect) {
        m_damperEffect->Stop();
        m_damperEffect->Release();
        m_damperEffect = nullptr;
    }
    if (m_springEffect) {
        m_springEffect->Stop();
        m_springEffect->Release();
        m_springEffect = nullptr;
    }
    if (m_sineEffect) {
        m_sineEffect->Stop();
        m_sineEffect->Release();
        m_sineEffect = nullptr;
    }
    m_ffbDevice = nullptr;
    m_ffbNeedsRestart = false;
    m_lastDamperCoef = -1;
    m_lastSpringCoef = -1;
    m_lastSineMag = 0xFFFFFFFFu;
    m_lastSinePeriod = 0xFFFFFFFFu;

    for (auto& d : m_devices) {
        if (d.device) {
            d.device->Unacquire();
            d.device->Release();
            d.device = nullptr;
        }
    }
    m_devices.clear();
}

void DirectInputWheel::Shutdown() {
    std::lock_guard<std::mutex> lock(m_mutex);
    ReleaseDevices();
    if (m_di) {
        m_di->Release();
        m_di = nullptr;
    }
    m_initialized = false;
}

BOOL CALLBACK DirectInputWheel::EnumDevicesCallback(const DIDEVICEINSTANCEW* instance, void* context) {
    auto* self = reinterpret_cast<DirectInputWheel*>(context);
    if (!self || !instance || !self->m_di) {
        return DIENUM_CONTINUE;
    }

    IDirectInputDevice8W* dev = nullptr;
    if (FAILED(self->m_di->CreateDevice(instance->guidInstance, &dev, nullptr)) || !dev) {
        return DIENUM_CONTINUE;
    }

    if (FAILED(dev->SetDataFormat(&c_dfDIJoystick2))) {
        dev->Release();
        return DIENUM_CONTINUE;
    }

    DIDEVCAPS caps{};
    caps.dwSize = sizeof(DIDEVCAPS);
    dev->GetCapabilities(&caps);

    // Normalize axis range to 0..65535 for consistent multi-vendor calibration
    DIPROPRANGE range{};
    range.diph.dwSize = sizeof(DIPROPRANGE);
    range.diph.dwHeaderSize = sizeof(DIPROPHEADER);
    range.diph.dwHow = DIPH_DEVICE;
    range.diph.dwObj = 0;
    range.lMin = 0;
    range.lMax = 65535;
    dev->SetProperty(DIPROP_RANGE, &range.diph);

    const std::string name = WideToUtf8(instance->tszProductName);
    const std::string guidStr = GuidToString(instance->guidInstance);
    const bool hasFfb = (caps.dwFlags & DIDC_FORCEFEEDBACK) != 0;
    const bool isGamepad = !hasFfb && LooksLikeGamepad(name);

    HWND coopHwnd = self->m_hwnd ? self->m_hwnd : GetDesktopWindow();
    dev->SetCooperativeLevel(coopHwnd, DISCL_BACKGROUND | DISCL_NONEXCLUSIVE);
    dev->Acquire();

    OpenDevice od{};
    od.info.name = name;
    od.info.guidStr = guidStr;
    od.info.guid = instance->guidInstance;
    od.info.hasFfb = hasFfb;
    od.info.isGamepad = isGamepad;
    od.device = dev;

    Core::Logger::Info("DirectInput device: '%s' GUID=%s FFB=%d Gamepad=%d",
                       name.c_str(), guidStr.c_str(), hasFfb ? 1 : 0, isGamepad ? 1 : 0);
    self->m_devices.push_back(std::move(od));
    return DIENUM_CONTINUE;
}

void DirectInputWheel::RefreshDevices() {
    std::lock_guard<std::mutex> lock(m_mutex);
    RefreshDevicesUnlocked();
}

void DirectInputWheel::RefreshDevicesUnlocked() {
    if (!m_initialized || !m_di) {
        return;
    }

    ReleaseDevices();
    m_di->EnumDevices(DI8DEVCLASS_GAMECTRL, &DirectInputWheel::EnumDevicesCallback, this, DIEDFL_ATTACHEDONLY);

    auto& cfg = Config::ConfigManager::Get();
    for (auto& d : m_devices) {
        if (!d.info.hasFfb || d.info.isGamepad) {
            continue;
        }
        if (cfg.ffbDeviceGuid.empty() || cfg.ffbDeviceGuid == d.info.guidStr) {
            if (SetupFfbEffects(d, m_hwnd)) {
                cfg.ffbDeviceGuid = d.info.guidStr;
                break;
            }
        }
    }
}

bool DirectInputWheel::SetupFfbEffects(OpenDevice& dev, HWND hwnd) {
    if (!dev.device || !dev.info.hasFfb) {
        return false;
    }

    HWND targetHwnd = hwnd ? hwnd : GetForegroundWindow();
    if (!targetHwnd) {
        return false;
    }

    dev.device->Unacquire();
    if (FAILED(dev.device->SetCooperativeLevel(targetHwnd, DISCL_EXCLUSIVE | DISCL_BACKGROUND))) {
        dev.device->SetCooperativeLevel(targetHwnd, DISCL_NONEXCLUSIVE | DISCL_BACKGROUND);
        dev.device->Acquire();
        Core::Logger::Error("Failed exclusive cooperative level for FFB on %s.", dev.info.name.c_str());
        return false;
    }

    // Turn off driver's built-in auto-center spring so mod controls 100% of SAT
    DIPROPDWORD autoCenter{};
    autoCenter.diph.dwSize = sizeof(DIPROPDWORD);
    autoCenter.diph.dwHeaderSize = sizeof(DIPROPHEADER);
    autoCenter.diph.dwHow = DIPH_DEVICE;
    autoCenter.diph.dwObj = 0;
    autoCenter.dwData = DIPROPAUTOCENTER_OFF;
    dev.device->SetProperty(DIPROP_AUTOCENTER, &autoCenter.diph);

    if (FAILED(dev.device->Acquire())) {
        Core::Logger::Error("Failed to acquire FFB device %s.", dev.info.name.c_str());
        return false;
    }

    DWORD rgAxes[1] = { DIJOFS_X };
    LONG rglDirection[1] = { 0 };

    // 1. Constant Force (SAT, alignment, impacts, soft-lock)
    DICONSTANTFORCE cf{ 0 };
    DIEFFECT eff{};
    eff.dwSize = sizeof(DIEFFECT);
    eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    eff.dwDuration = INFINITE;
    eff.dwSamplePeriod = 0;
    eff.dwGain = DI_FFNOMINALMAX;
    eff.dwTriggerButton = DIEB_NOTRIGGER;
    eff.dwTriggerRepeatInterval = 0;
    eff.cAxes = 1;
    eff.rgdwAxes = rgAxes;
    eff.rglDirection = rglDirection;
    eff.cbTypeSpecificParams = sizeof(DICONSTANTFORCE);
    eff.lpvTypeSpecificParams = &cf;

    if (SUCCEEDED(dev.device->CreateEffect(GUID_ConstantForce, &eff, &m_constantEffect, nullptr)) && m_constantEffect) {
        m_constantEffect->Start(1, 0);
    }

    // 2. Damper (stationary friction / gyroscopic damping)
    DICONDITION cond{};
    cond.lOffset = 0;
    cond.lPositiveCoefficient = 0;
    cond.lNegativeCoefficient = 0;
    cond.dwPositiveSaturation = DI_FFNOMINALMAX;
    cond.dwNegativeSaturation = DI_FFNOMINALMAX;
    cond.lDeadBand = 0;

    DIEFFECT condEff = eff;
    condEff.cbTypeSpecificParams = sizeof(DICONDITION);
    condEff.lpvTypeSpecificParams = &cond;

    if (SUCCEEDED(dev.device->CreateEffect(GUID_Damper, &condEff, &m_damperEffect, nullptr)) && m_damperEffect) {
        m_damperEffect->Start(1, 0);
    }

    // 3. Periodic Sine (road texture, suspension bumps, grip-limit, wheelspin, lockup)
    DIPERIODIC sine{};
    sine.dwMagnitude = 0;
    sine.lOffset = 0;
    sine.dwPhase = 0;
    sine.dwPeriod = static_cast<DWORD>(DI_SECONDS / 24);

    DIEFFECT sineEff = eff;
    sineEff.cbTypeSpecificParams = sizeof(DIPERIODIC);
    sineEff.lpvTypeSpecificParams = &sine;
    if (SUCCEEDED(dev.device->CreateEffect(GUID_Sine, &sineEff, &m_sineEffect, nullptr)) && m_sineEffect) {
        m_sineEffect->Start(1, 0);
    }

    m_ffbDevice = dev.device;
    dev.ffbAcquired = true;

    // Query DIDEVCAPS::dwFFSamplePeriod (BeamNG hardwareInput.lua:68-70)
    DIDEVCAPS caps{};
    caps.dwSize = sizeof(DIDEVCAPS);
    if (SUCCEEDED(dev.device->GetCapabilities(&caps)) && caps.dwFFSamplePeriod > 0) {
        const int hwHz = static_cast<int>(1000000u / caps.dwFFSamplePeriod);
        m_hwMaxFfbHz = std::clamp(hwHz, 30, 400);
    } else {
        m_hwMaxFfbHz = 400;
    }
    Core::Logger::Info("FFB effects initialized on '%s' (hwMaxFfbHz=%d).", dev.info.name.c_str(), m_hwMaxFfbHz);
    return m_constantEffect != nullptr;
}

void DirectInputWheel::SetFfbDevice(const std::string& guidStr, HWND hwnd) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_hwnd = hwnd;
    Config::ConfigManager::Get().ffbDeviceGuid = guidStr;

    if (m_constantEffect) { m_constantEffect->Stop(); m_constantEffect->Release(); m_constantEffect = nullptr; }
    if (m_damperEffect) { m_damperEffect->Stop(); m_damperEffect->Release(); m_damperEffect = nullptr; }
    if (m_springEffect) { m_springEffect->Stop(); m_springEffect->Release(); m_springEffect = nullptr; }
    if (m_sineEffect) { m_sineEffect->Stop(); m_sineEffect->Release(); m_sineEffect = nullptr; }
    m_ffbDevice = nullptr;
    m_ffbNeedsRestart = false;
    m_lastDamperCoef = -1;
    m_lastSpringCoef = -1;
    m_lastSineMag = 0xFFFFFFFFu;
    m_lastSinePeriod = 0xFFFFFFFFu;

    for (auto& d : m_devices) {
        if (d.info.guidStr == guidStr && d.info.hasFfb) {
            SetupFfbEffects(d, m_hwnd);
            break;
        }
    }
}

float DirectInputWheel::EvaluateAxisCurve(int raw, const Config::AxisBinding& b, bool bipolar) {
    const float span = static_cast<float>(b.rawMax - b.rawMin);
    if (std::abs(span) < 1.0f) {
        return 0.0f;
    }

    float t = std::clamp(static_cast<float>(raw - b.rawMin) / span, 0.0f, 1.0f);
    if (b.invert) {
        t = 1.0f - t;
    }

    if (bipolar) {
        const float signedVal = t * 2.0f - 1.0f;
        const float absVal = std::abs(signedVal);
        const float low = std::clamp(b.insideDeadzone, 0.0f, 0.45f);
        const float high = std::clamp(1.0f - b.outsideDeadzone, low + 0.05f, 1.0f);
        if (absVal <= low) return 0.0f;
        float norm = std::clamp((absVal - low) / (high - low), 0.0f, 1.0f);
        norm = std::pow(norm, std::clamp(b.linearity, 0.2f, 3.0f));
        return (signedVal >= 0.0f) ? norm : -norm;
    }

    const float low = std::clamp(b.insideDeadzone, 0.0f, 0.45f);
    const float high = std::clamp(1.0f - b.outsideDeadzone, low + 0.05f, 1.0f);
    if (t <= low) return 0.0f;
    const float norm = std::clamp((t - low) / (high - low), 0.0f, 1.0f);
    return std::pow(norm, std::clamp(b.linearity, 0.2f, 3.0f));
}

int DirectInputWheel::ReadAxisValue(const std::string& guidStr, int axisIdx) const {
    if (guidStr.empty() || axisIdx < 0 || axisIdx >= 8) {
        return 32767;
    }
    for (const auto& d : m_devices) {
        if (d.info.guidStr == guidStr) {
            return d.info.rawAxes[static_cast<size_t>(axisIdx)];
        }
    }
    return 32767;
}

bool DirectInputWheel::ReadButtonValue(const std::string& guidStr, int btnIdx) const {
    if (guidStr.empty() || btnIdx < 0 || btnIdx >= 132) {
        return false;
    }
    for (const auto& d : m_devices) {
        if (d.info.guidStr == guidStr) {
            return d.info.buttons[static_cast<size_t>(btnIdx)];
        }
    }
    return false;
}

void DirectInputWheel::BeginAxisCapture(Config::AxisRole role) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_capturingButton = false;
    m_capturingAxis = true;
    m_captureAxisRole = role;
    m_captureAxisBaseline.clear();
    for (const auto& d : m_devices) {
        m_captureAxisBaseline.push_back(d.info.rawAxes);
    }
}

void DirectInputWheel::BeginButtonCapture(Config::ButtonRole role) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_capturingAxis = false;
    m_capturingButton = true;
    m_captureButtonRole = role;
}

void DirectInputWheel::CancelCapture() {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_capturingAxis = false;
    m_capturingButton = false;
}

bool DirectInputWheel::IsCapturingAxis(Config::AxisRole* outRole) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (outRole) *outRole = m_captureAxisRole;
    return m_capturingAxis;
}

bool DirectInputWheel::IsCapturingButton(Config::ButtonRole* outRole) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (outRole) *outRole = m_captureButtonRole;
    return m_capturingButton;
}

void DirectInputWheel::ProcessCaptures() {
    if (m_capturingAxis && m_captureAxisBaseline.size() == m_devices.size()) {
        for (size_t di = 0; di < m_devices.size(); ++di) {
            if (m_devices[di].info.isGamepad) continue;
            for (int ax = 0; ax < 8; ++ax) {
                const int diff = std::abs(m_devices[di].info.rawAxes[ax] - m_captureAxisBaseline[di][ax]);
                if (diff > 12000) {
                    auto& binding = Config::ConfigManager::Get().axes[static_cast<size_t>(m_captureAxisRole)];
                    binding.deviceGuid = m_devices[di].info.guidStr;
                    binding.axisIndex = ax;
                    binding.rawMin = 0;
                    binding.rawMax = 65535;
                    Core::Logger::Info("Captured axis %s -> %s axis %d",
                                       Config::ModConfig::AxisRoleName(m_captureAxisRole),
                                       m_devices[di].info.name.c_str(), ax);
                    m_capturingAxis = false;
                    return;
                }
            }
        }
    }

    if (m_capturingButton) {
        for (const auto& d : m_devices) {
            if (d.info.isGamepad) continue;
            for (int b = 0; b < 132; ++b) {
                if (d.info.buttons[b]) {
                    auto& binding = Config::ConfigManager::Get().buttons[static_cast<size_t>(m_captureButtonRole)];
                    binding.deviceGuid = d.info.guidStr;
                    binding.buttonIndex = b;
                    Core::Logger::Info("Captured button %s -> %s button %d",
                                       Config::ModConfig::ButtonRoleName(m_captureButtonRole),
                                       d.info.name.c_str(), b);
                    m_capturingButton = false;
                    return;
                }
            }
        }
    }
}

bool DirectInputWheel::Poll(WheelInputState& outState) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_initialized) {
        return false;
    }

    const ULONGLONG nowTick = GetTickCount64();
    const auto& cfgCur = Config::ConfigManager::Get();
    const std::string& steerGuid = cfgCur.axes[static_cast<size_t>(Config::AxisRole::Steering)].deviceGuid;
    bool primaryOk = false;
    bool hasPrimaryDevice = false;

    for (auto& d : m_devices) {
        if (!d.device) continue;
        const bool isPrimary = (d.device == m_ffbDevice) || (!steerGuid.empty() && d.info.guidStr == steerGuid);
        if (isPrimary) hasPrimaryDevice = true;

        HRESULT pollHr = d.device->Poll();
        if (FAILED(pollHr)) {
            if (SUCCEEDED(d.device->Acquire())) {
                if (d.device == m_ffbDevice) {
                    m_ffbNeedsRestart = true;
                }
                pollHr = d.device->Poll();
            }
        }

        DIJOYSTATE2 js{};
        HRESULT stateHr = SUCCEEDED(pollHr) ? d.device->GetDeviceState(sizeof(DIJOYSTATE2), &js) : pollHr;
        if (FAILED(stateHr) && SUCCEEDED(d.device->Acquire())) {
            if (d.device == m_ffbDevice) {
                m_ffbNeedsRestart = true;
            }
            if (SUCCEEDED(d.device->Poll())) {
                stateHr = d.device->GetDeviceState(sizeof(DIJOYSTATE2), &js);
            }
        }

        if (SUCCEEDED(stateHr)) {
            if (isPrimary) primaryOk = true;
            d.info.rawAxes[0] = js.lX;
            d.info.rawAxes[1] = js.lY;
            d.info.rawAxes[2] = js.lZ;
            d.info.rawAxes[3] = js.lRx;
            d.info.rawAxes[4] = js.lRy;
            d.info.rawAxes[5] = js.lRz;
            d.info.rawAxes[6] = js.rglSlider[0];
            d.info.rawAxes[7] = js.rglSlider[1];
            for (int i = 0; i < 128; ++i) {
                d.info.buttons[i] = (js.rgbButtons[i] & 0x80) != 0;
            }
            // D-Pad (POV Hat 0): 128=Up, 129=Right, 130=Down, 131=Left
            const DWORD pov = js.rgdwPOV[0];
            const bool povCentered = (LOWORD(pov) == 0xFFFF);
            d.info.buttons[128] = !povCentered && (pov >= 31500 || pov <= 4500);
            d.info.buttons[129] = !povCentered && (pov >= 4500 && pov <= 13500);
            d.info.buttons[130] = !povCentered && (pov >= 13500 && pov <= 22500);
            d.info.buttons[131] = !povCentered && (pov >= 22500 && pov <= 31500);
        }
    }

    if (hasPrimaryDevice && !primaryOk) {
        if (m_pollFailSinceTick == 0) {
            m_pollFailSinceTick = nowTick;
        } else if ((nowTick - m_pollFailSinceTick) >= 1500) {
            if ((nowTick - m_lastPollWarnTick) >= 2000) {
                m_lastPollWarnTick = nowTick;
                Core::Logger::Info("DirectInput: wheel device input lost; attempting auto re-enumeration.");
            }
            m_pollFailSinceTick = nowTick;
            RefreshDevicesUnlocked();
        }
    } else {
        m_pollFailSinceTick = 0;
    }

    ProcessCaptures();

    const auto& cfg = Config::ConfigManager::Get();
    auto evalAxis = [&](Config::AxisRole role, bool bipolar) -> float {
        const auto& b = cfg.axes[static_cast<size_t>(role)];
        if (b.axisIndex < 0 || b.deviceGuid.empty()) return 0.0f;
        return EvaluateAxisCurve(ReadAxisValue(b.deviceGuid, b.axisIndex), b, bipolar);
    };

    auto evalBtn = [&](Config::ButtonRole role) -> bool {
        const auto& b = cfg.buttons[static_cast<size_t>(role)];
        return ReadButtonValue(b.deviceGuid, b.buttonIndex);
    };

    outState.steering = evalAxis(Config::AxisRole::Steering, true);
    outState.throttle = evalAxis(Config::AxisRole::Throttle, false);
    outState.brake = evalAxis(Config::AxisRole::Brake, false);
    outState.clutch = evalAxis(Config::AxisRole::Clutch, false);
    outState.handbrake = evalAxis(Config::AxisRole::Handbrake, false);

    outState.hShifterGear = 0;
    if (evalBtn(Config::ButtonRole::GearR)) outState.hShifterGear = -1;
    else if (evalBtn(Config::ButtonRole::Gear1)) outState.hShifterGear = 1;
    else if (evalBtn(Config::ButtonRole::Gear2)) outState.hShifterGear = 2;
    else if (evalBtn(Config::ButtonRole::Gear3)) outState.hShifterGear = 3;
    else if (evalBtn(Config::ButtonRole::Gear4)) outState.hShifterGear = 4;
    else if (evalBtn(Config::ButtonRole::Gear5)) outState.hShifterGear = 5;
    else if (evalBtn(Config::ButtonRole::Gear6)) outState.hShifterGear = 6;

    outState.shiftUp = evalBtn(Config::ButtonRole::ShiftUp);
    outState.shiftDown = evalBtn(Config::ButtonRole::ShiftDown);
    outState.speedLimiter = evalBtn(Config::ButtonRole::SpeedLimiter);
    outState.cameraToggle = evalBtn(Config::ButtonRole::CameraToggle);
    outState.lookLeft = evalBtn(Config::ButtonRole::LookLeft);
    outState.lookRight = evalBtn(Config::ButtonRole::LookRight);
    outState.lookBack = evalBtn(Config::ButtonRole::LookBack);
    outState.ignition = evalBtn(Config::ButtonRole::Ignition);
    if (evalBtn(Config::ButtonRole::HandbrakeButton)) {
        outState.handbrake = 1.0f;
    }

    m_lastState = outState;
    return !m_devices.empty();
}

void DirectInputWheel::SetManualTestForce(float force, float damper, int durationMs) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_testForce = std::clamp(force, -1.0f, 1.0f);
    m_testDamper = std::clamp(damper, 0.0f, 1.0f);
    m_testUntilTick = GetTickCount64() + static_cast<ULONGLONG>((std::max)(0, durationMs));
}

void DirectInputWheel::ApplyFfb(const FfbForces& forces) {
    std::lock_guard<std::mutex> lock(m_mutex);
    const auto& cfg = Config::ConfigManager::Get();

    float targetConstant = forces.constantForce;
    float targetDamper = forces.damper;
    float targetSine = std::abs(forces.surfaceRumble);
    if (GetTickCount64() < m_testUntilTick) {
        targetConstant = m_testForce;
        targetDamper = m_testDamper;
        targetSine = 0.0f;
    }

    FfbForces recorded = forces;
    recorded.rawPreClip = targetConstant;

    if (!cfg.ffbEnabled || !m_ffbDevice || !m_constantEffect) {
        recorded.outputPostClip = 0.0f;
        m_lastFfb = recorded;
        return;
    }

    // Linearize wheel deadzone + BeamNG hyperbolic soft-knee after MasterGain so high gains boost feel without square clipping
    float scaled = targetConstant * cfg.masterGain;
    {
        constexpr float kKnee = 0.88f;
        const float a = std::abs(scaled);
        if (a > kKnee) {
            const float ex = a - kKnee;
            const float comp = a - (ex * ex) / (ex + 1.0f - kKnee + 1e-6f);
            scaled = (scaled >= 0.0f) ? comp : -comp;
        }
    }
    scaled = std::clamp(scaled, -1.0f, 1.0f);
    const float absScaled = std::abs(scaled);
    if (cfg.useLutCurve && m_lutLoaded && m_lutPoints.size() >= 2 && absScaled > 1e-4f) {
        // BeamNG hydros.lua:186-201 getDriverForce multi-point monotonic LUT lookup
        std::pair<float, float> prev{0.0f, 0.0f};
        std::pair<float, float> nxt{1.0f, 1.0f};
        for (const auto& pt : m_lutPoints) {
            nxt = pt;
            if (pt.second > absScaled || pt.second >= 0.9999f) break;
            prev = nxt;
        }
        const float denom = (std::max)(nxt.second - prev.second, 1e-5f);
        const float normResult = std::clamp(prev.first + (absScaled - prev.second) * (nxt.first - prev.first) / denom, 0.0f, 1.0f);
        scaled = (scaled >= 0.0f) ? normResult : -normResult;
    } else {
        const float minF = std::clamp(cfg.minForce, 0.0f, 0.25f);
        if (minF > 0.001f && absScaled > 1e-4f) {
            constexpr float kDeadzoneIn = 0.02f;
            float mapped = 0.0f;
            if (absScaled < kDeadzoneIn) {
                mapped = (absScaled / kDeadzoneIn) * minF;
            } else {
                mapped = minF + ((absScaled - kDeadzoneIn) / (1.0f - kDeadzoneIn)) * (1.0f - minF);
            }
            scaled = (scaled >= 0.0f) ? mapped : -mapped;
        }
    }
    if (cfg.invertFfb) {
        scaled = -scaled;
    }
    const float compressed = std::clamp(scaled, -1.0f, 1.0f);
    recorded.outputPostClip = compressed;
    m_lastFfb = recorded;

    LONG mag = static_cast<LONG>(std::clamp(compressed, -1.0f, 1.0f) * 10000.0f);
    DICONSTANTFORCE cf{ mag };
    DIEFFECT eff{};
    eff.dwSize = sizeof(DIEFFECT);
    eff.cbTypeSpecificParams = sizeof(DICONSTANTFORCE);
    eff.lpvTypeSpecificParams = &cf;
    const auto sendStart = std::chrono::steady_clock::now();
    const DWORD paramFlags = m_ffbNeedsRestart
        ? (DIEP_TYPESPECIFICPARAMS | DIEP_START)
        : DIEP_TYPESPECIFICPARAMS;
    HRESULT hr = m_constantEffect->SetParameters(&eff, paramFlags);
    if (m_ffbNeedsRestart && SUCCEEDED(hr)) {
        if (m_damperEffect) m_damperEffect->Start(1, 0);
        if (m_sineEffect) m_sineEffect->Start(1, 0);
        m_ffbNeedsRestart = false;
    }
    const float sendMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - sendStart).count();
    m_ffbSendMsSmooth += (std::clamp(sendMs, 0.05f, 40.0f) - m_ffbSendMsSmooth) * 0.05f;
    {
        // BeamNG hydros.lua:573-575 adaptive USB safe update rate heuristic
        const float detectedHz = 1000.0f / (std::max)(m_ffbSendMsSmooth, 0.25f);
        const int safeHz = std::clamp(static_cast<int>(std::floor(std::clamp(detectedHz, 30.0f, 2000.0f) * 0.5f)), 30, m_hwMaxFfbHz);
        m_adaptiveFfbHz = safeHz;
    }
    if (hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED) {
        if (SUCCEEDED(m_ffbDevice->Acquire())) {
            m_constantEffect->SetParameters(&eff, DIEP_TYPESPECIFICPARAMS | DIEP_START);
            if (m_damperEffect) m_damperEffect->Start(1, 0);
            if (m_sineEffect) m_sineEffect->Start(1, 0);
            m_ffbNeedsRestart = false;
        } else {
            m_ffbNeedsRestart = true;
        }
    }

    if (m_sineEffect) {
        const DWORD sMag = static_cast<DWORD>(std::clamp(targetSine * cfg.masterGain, 0.0f, 1.0f) * 10000.0f);
        const float hz = std::clamp(forces.rumbleFreqHz, 8.0f, 60.0f);
        const DWORD sPer = static_cast<DWORD>(static_cast<float>(DI_SECONDS) / hz);
        if (m_lastSineMag == 0xFFFFFFFFu || std::abs(static_cast<int>(sMag) - static_cast<int>(m_lastSineMag)) > 80 ||
            std::abs(static_cast<int>(sPer) - static_cast<int>(m_lastSinePeriod)) > 2500) {
            DIPERIODIC sine{};
            sine.dwMagnitude = sMag;
            sine.lOffset = 0;
            sine.dwPhase = 0;
            sine.dwPeriod = sPer;
            DIEFFECT seff{};
            seff.dwSize = sizeof(DIEFFECT);
            seff.cbTypeSpecificParams = sizeof(DIPERIODIC);
            seff.lpvTypeSpecificParams = &sine;
            if (SUCCEEDED(m_sineEffect->SetParameters(&seff, DIEP_TYPESPECIFICPARAMS))) {
                m_lastSineMag = sMag;
                m_lastSinePeriod = sPer;
            }
        }
    }

    if (m_damperEffect) {
        const LONG dCoef = static_cast<LONG>(std::clamp(targetDamper * cfg.masterGain, 0.0f, 1.0f) * 10000.0f);
        if (m_lastDamperCoef < 0 || std::abs(dCoef - m_lastDamperCoef) > 50) {
            DICONDITION cond{};
            cond.lPositiveCoefficient = dCoef;
            cond.lNegativeCoefficient = dCoef;
            cond.dwPositiveSaturation = DI_FFNOMINALMAX;
            cond.dwNegativeSaturation = DI_FFNOMINALMAX;
            DIEFFECT deff{};
            deff.dwSize = sizeof(DIEFFECT);
            deff.cbTypeSpecificParams = sizeof(DICONDITION);
            deff.lpvTypeSpecificParams = &cond;
            if (SUCCEEDED(m_damperEffect->SetParameters(&deff, DIEP_TYPESPECIFICPARAMS))) {
                m_lastDamperCoef = dCoef;
            }
        }
    }

    if (m_springEffect) {
        const LONG sCoef = static_cast<LONG>(std::clamp(forces.spring * cfg.masterGain, 0.0f, 1.0f) * 10000.0f);
        if (m_lastSpringCoef < 0 || std::abs(sCoef - m_lastSpringCoef) > 50) {
            DICONDITION cond{};
            cond.lPositiveCoefficient = sCoef;
            cond.lNegativeCoefficient = sCoef;
            cond.dwPositiveSaturation = DI_FFNOMINALMAX;
            cond.dwNegativeSaturation = DI_FFNOMINALMAX;
            DIEFFECT seff{};
            seff.dwSize = sizeof(DIEFFECT);
            seff.cbTypeSpecificParams = sizeof(DICONDITION);
            seff.lpvTypeSpecificParams = &cond;
            if (SUCCEEDED(m_springEffect->SetParameters(&seff, DIEP_TYPESPECIFICPARAMS))) {
                m_lastSpringCoef = sCoef;
            }
        }
    }
}

std::vector<DeviceInfo> DirectInputWheel::GetDevicesSnapshot() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<DeviceInfo> res;
    res.reserve(m_devices.size());
    for (const auto& d : m_devices) {
        res.push_back(d.info);
    }
    return res;
}

WheelInputState DirectInputWheel::GetLastStateSnapshot() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastState;
}

FfbForces DirectInputWheel::GetLastFfbSnapshot() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastFfb;
}

bool DirectInputWheel::ReloadLut() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return ReloadLutUnlocked();
}

bool DirectInputWheel::ReloadLutUnlocked() {
    m_lutPoints.clear();
    m_lutLoaded = false;

    wchar_t base[MAX_PATH]{};
    if (!GetEnvironmentVariableW(L"LOCALAPPDATA", base, MAX_PATH)) {
        return false;
    }
    const std::filesystem::path dir = std::filesystem::path(base) / L"MafiaDEWheel";
    std::filesystem::path lutPath = dir / L"wheel.lut";
    std::error_code ec;
    if (!std::filesystem::exists(lutPath, ec)) {
        lutPath = dir / L"wheel.csv";
        if (!std::filesystem::exists(lutPath, ec)) {
            return false;
        }
    }

    std::ifstream in(lutPath);
    if (!in.is_open()) return false;

    std::vector<std::pair<float, float>> raw;
    std::string line;
    float maxX = 0.0f;
    float maxY = 0.0f;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        for (char& c : line) {
            if (c == '|' || c == ',' || c == ';') c = ' ';
        }
        std::istringstream iss(line);
        float x = 0.0f, y = 0.0f;
        if (iss >> x >> y) {
            if (x >= 0.0f && y >= 0.0f) {
                raw.emplace_back(x, y);
                if (x > maxX) maxX = x;
                if (y > maxY) maxY = y;
            }
        }
    }
    if (raw.size() < 2 || maxX <= 1e-6f || maxY <= 1e-6f) {
        return false;
    }

    // BeamNG hydros.lua:162-176: normalize [0..1] and enforce strict monotonicity backwards from {1,1}
    raw.insert(raw.begin(), {0.0f, 0.0f});
    for (auto& p : raw) {
        p.first /= maxX;
        p.second /= maxY;
    }
    std::vector<std::pair<float, float>> result;
    result.emplace_back(1.0f, 1.0f);
    for (int i = static_cast<int>(raw.size()) - 1; i >= 0; --i) {
        if (raw[static_cast<size_t>(i)].first < result.front().first &&
            raw[static_cast<size_t>(i)].second < result.front().second) {
            result.insert(result.begin(), raw[static_cast<size_t>(i)]);
        }
    }
    if (result.size() < 2) return false;

    m_lutPoints = std::move(result);
    m_lutLoaded = true;
    Core::Logger::Info("Loaded multi-point FFB LUT (%zu monotonic points).", m_lutPoints.size());
    return true;
}

bool DirectInputWheel::IsLutLoaded() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lutLoaded;
}

int DirectInputWheel::GetAdaptiveFfbHz() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_adaptiveFfbHz;
}

float DirectInputWheel::GetFfbSendMs() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_ffbSendMsSmooth;
}

int DirectInputWheel::GetRecommendedSleepUs() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    const int hz = std::clamp(m_adaptiveFfbHz, 30, 400);
    return std::clamp(1000000 / hz, 2500, 33333);
}

} // namespace MafiaWheel::Input
