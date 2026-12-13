#pragma once

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>
#include <array>
#include <string>

namespace MafiaWheel::Config {

enum class AxisRole : int {
    Steering = 0,
    Throttle,
    Brake,
    Clutch,
    Handbrake,
    Count
};

enum class ButtonRole : int {
    GearR = 0,
    Gear1,
    Gear2,
    Gear3,
    Gear4,
    Gear5,
    Gear6,
    ShiftUp,
    ShiftDown,
    SpeedLimiter,
    CameraToggle,
    LookLeft,
    LookRight,
    LookBack,
    HandbrakeButton,
    Ignition,
    Count
};

struct AxisBinding {
    std::string deviceGuid;
    int axisIndex = -1;     // 0:lX, 1:lY, 2:lZ, 3:lRx, 4:lRy, 5:lRz, 6:Slider0, 7:Slider1
    bool invert = false;
    int rawMin = 0;
    int rawMax = 65535;
    float insideDeadzone = 0.02f;
    float outsideDeadzone = 0.0f;
    float linearity = 1.0f;
};

struct ButtonBinding {
    std::string deviceGuid;
    int buttonIndex = -1;
};

struct VehicleProfile {
    std::string vehicleId = "default";
    float steeringLockDegrees = 35.0f;
    float wheelRotationDegrees = 900.0f;
    float ffbMultiplier = 1.0f;
    int maxGears = 3;
};

struct ModConfig {
    bool enabled = true;
    float wheelRotationDegrees = 900.0f;
    float steeringSensitivity = 1.00f;
    bool overrideAutoCountersteer = true;
    bool useHShifter = true;
    bool useClutch = true;
    bool autoHeelToe = false;

    bool ffbEnabled = true;
    bool recordTelemetry = false; // runtime only (not persisted): CSV recorder for FFB signal validation
    bool invertFfb = false;
    float masterGain = 1.25f;
    float mechanicalGain = 1.00f;
    float pneumaticGain = 1.00f;
    float loadSensitivity = 0.65f;
    float damperGain = 0.25f;
    float surfaceGain = 0.40f;
    float collisionGain = 0.80f;

    // Advanced per-vehicle & BeamNG FFB tuning
    bool useVehiclePhysicsProfile = true;
    float minForce = 0.045f;
    float ffbSmoothing = 150.0f;  // BeamNG smoothing scale (50..400, default 150)
    float gforceCoef = 0.15f;     // BeamNG lateral-G scrub feedback
    float softlockGain = 0.75f;   // BeamNG rebound-damped softlock strength (0..1)
    float massFfbScale = 1.00f;
    float casterScale = 1.00f;
    float tyreStiffnessScale = 1.00f;
    float suspensionBumpScale = 1.00f;
    float gripLimitVibGain = 1.00f;
    float starterDamageGain = 1.00f;

    // BeamNG steering angle match, USB rate, LUT, soft-ground drag & pedal curves
    int steeringLockType = 2;       // 0=Off, 1=1:1, 2=FasterIfNeeded, 3=Auto1:1
    bool adaptiveUsbRate = true;    // DIDEVCAPS + ffbSendms safe update rate [30..400 Hz]
    bool useLutCurve = false;       // Optional %LOCALAPPDATA%\MafiaDEWheel\wheel.lut
    bool pureConstantForceFfb = false;
    float softGroundDragGain = 1.00f;
    float brakeInputSplit = 1.00f;
    float brakeSplitCoef = 1.00f;
    float brakeDelayMs = 0.0f;
    float throttleMapGain = 0.00f;

    std::string ffbDeviceGuid;
    std::array<AxisBinding, static_cast<size_t>(AxisRole::Count)> axes{};
    std::array<ButtonBinding, static_cast<size_t>(ButtonRole::Count)> buttons{};
    VehicleProfile defaultProfile{};

    static const char* AxisRoleName(AxisRole role);
    static const char* ButtonRoleName(ButtonRole role);
    static const char* AxisRoleLabelPtBr(AxisRole role);
    static const char* ButtonRoleLabelPtBr(ButtonRole role);
};

class ConfigManager {
public:
    static void Initialize(HMODULE moduleHandle);
    static ModConfig& Get();
    static bool Load();
    static bool Save();
    static std::wstring GetIniPath();
};

} // namespace MafiaWheel::Config
