#include "Config.hpp"
#include "core/Logger.hpp"

#include <cstdio>
#include <filesystem>
#include <mutex>

namespace MafiaWheel::Config {

namespace {

std::wstring g_iniPath;
ModConfig g_config;
std::mutex g_cfgMutex;

std::string ReadString(const wchar_t* section, const wchar_t* key, const char* defVal) {
    wchar_t wKey[64]{};
    wchar_t wDef[256]{};
    wchar_t wBuf[512]{};
    MultiByteToWideChar(CP_UTF8, 0, key ? reinterpret_cast<const char*>(key) : "", -1, wKey, 64);
    (void)wKey;
    MultiByteToWideChar(CP_UTF8, 0, defVal, -1, wDef, 256);
    GetPrivateProfileStringW(section, key, wDef, wBuf, 512, g_iniPath.c_str());

    char utf8[512]{};
    WideCharToMultiByte(CP_UTF8, 0, wBuf, -1, utf8, 512, nullptr, nullptr);
    return std::string(utf8);
}

int ReadInt(const wchar_t* section, const wchar_t* key, int defVal) {
    return static_cast<int>(GetPrivateProfileIntW(section, key, defVal, g_iniPath.c_str()));
}

bool ReadBool(const wchar_t* section, const wchar_t* key, bool defVal) {
    wchar_t wBuf[32]{};
    GetPrivateProfileStringW(section, key, defVal ? L"true" : L"false", wBuf, 32, g_iniPath.c_str());
    return (_wcsicmp(wBuf, L"true") == 0 || _wcsicmp(wBuf, L"1") == 0);
}

float ReadFloat(const wchar_t* section, const wchar_t* key, float defVal) {
    wchar_t wDef[64]{};
    wchar_t wBuf[64]{};
    swprintf_s(wDef, L"%.4f", defVal);
    GetPrivateProfileStringW(section, key, wDef, wBuf, 64, g_iniPath.c_str());
    return static_cast<float>(_wtof(wBuf));
}

void WriteString(const wchar_t* section, const wchar_t* key, const std::string& val) {
    wchar_t wBuf[512]{};
    MultiByteToWideChar(CP_UTF8, 0, val.c_str(), -1, wBuf, 512);
    WritePrivateProfileStringW(section, key, wBuf, g_iniPath.c_str());
}

void WriteInt(const wchar_t* section, const wchar_t* key, int val) {
    wchar_t wBuf[64]{};
    swprintf_s(wBuf, L"%d", val);
    WritePrivateProfileStringW(section, key, wBuf, g_iniPath.c_str());
}

void WriteBool(const wchar_t* section, const wchar_t* key, bool val) {
    WritePrivateProfileStringW(section, key, val ? L"true" : L"false", g_iniPath.c_str());
}

void WriteFloat(const wchar_t* section, const wchar_t* key, float val) {
    wchar_t wBuf[64]{};
    swprintf_s(wBuf, L"%.4f", val);
    WritePrivateProfileStringW(section, key, wBuf, g_iniPath.c_str());
}

std::wstring ToWide(const char* s) {
    wchar_t buf[128]{};
    MultiByteToWideChar(CP_UTF8, 0, s, -1, buf, 128);
    return std::wstring(buf);
}

} // namespace

const char* ModConfig::AxisRoleName(AxisRole role) {
    switch (role) {
        case AxisRole::Steering:  return "Steering";
        case AxisRole::Throttle:  return "Throttle";
        case AxisRole::Brake:     return "Brake";
        case AxisRole::Clutch:    return "Clutch";
        case AxisRole::Handbrake: return "Handbrake";
        default: return "Unknown";
    }
}

const char* ModConfig::ButtonRoleName(ButtonRole role) {
    switch (role) {
        case ButtonRole::GearR:        return "GearR";
        case ButtonRole::Gear1:        return "Gear1";
        case ButtonRole::Gear2:        return "Gear2";
        case ButtonRole::Gear3:        return "Gear3";
        case ButtonRole::Gear4:        return "Gear4";
        case ButtonRole::Gear5:        return "Gear5";
        case ButtonRole::Gear6:        return "Gear6";
        case ButtonRole::ShiftUp:      return "ShiftUp";
        case ButtonRole::ShiftDown:    return "ShiftDown";
        case ButtonRole::SpeedLimiter: return "SpeedLimiter";
        case ButtonRole::CameraToggle: return "CameraToggle";
        case ButtonRole::LookLeft:     return "LookLeft";
        case ButtonRole::LookRight:    return "LookRight";
        case ButtonRole::LookBack:        return "LookBack";
        case ButtonRole::HandbrakeButton: return "HandbrakeButton";
        case ButtonRole::Ignition:        return "Ignition";
        default: return "Unknown";
    }
}

const char* ModConfig::AxisRoleLabelPtBr(AxisRole role) {
    switch (role) {
        case AxisRole::Steering:  return "Direcao (Volante)";
        case AxisRole::Throttle:  return "Acelerador";
        case AxisRole::Brake:     return "Freio";
        case AxisRole::Clutch:    return "Embreagem";
        case AxisRole::Handbrake: return "Freio de Mao (Eixo)";
        default: return "Desconhecido";
    }
}

const char* ModConfig::ButtonRoleLabelPtBr(ButtonRole role) {
    switch (role) {
        case ButtonRole::GearR:        return "Marcha Re";
        case ButtonRole::Gear1:        return "1a Marcha";
        case ButtonRole::Gear2:        return "2a Marcha";
        case ButtonRole::Gear3:        return "3a Marcha";
        case ButtonRole::Gear4:        return "4a Marcha";
        case ButtonRole::Gear5:        return "5a Marcha";
        case ButtonRole::Gear6:        return "6a Marcha";
        case ButtonRole::ShiftUp:      return "Subir Marcha";
        case ButtonRole::ShiftDown:    return "Reduzir Marcha";
        case ButtonRole::SpeedLimiter: return "Limitador Vel.";
        case ButtonRole::CameraToggle: return "Trocar Camera";
        case ButtonRole::LookLeft:     return "Olhar Esquerda";
        case ButtonRole::LookRight:    return "Olhar Direita";
        case ButtonRole::LookBack:        return "Olhar Atras";
        case ButtonRole::HandbrakeButton: return "Freio de Mao (Btn)";
        case ButtonRole::Ignition:        return "Ignicao / Partida";
        default: return "Desconhecido";
    }
}

void ConfigManager::Initialize(HMODULE moduleHandle) {
    wchar_t localAppData[MAX_PATH]{};
    std::filesystem::path dirPath;
    if (GetEnvironmentVariableW(L"LOCALAPPDATA", localAppData, MAX_PATH) > 0) {
        dirPath = std::filesystem::path(localAppData) / L"MafiaDEWheel";
    } else {
        wchar_t modulePath[MAX_PATH]{};
        GetModuleFileNameW(moduleHandle, modulePath, MAX_PATH);
        dirPath = std::filesystem::path(modulePath).parent_path();
    }

    std::error_code ec;
    std::filesystem::create_directories(dirPath, ec);
    const std::filesystem::path targetIni = dirPath / L"MafiaDEWheel.ini";

    // Seed from scripts\MafiaDEWheel.ini on first run if present
    if (!std::filesystem::exists(targetIni, ec)) {
        wchar_t modulePath[MAX_PATH]{};
        GetModuleFileNameW(moduleHandle, modulePath, MAX_PATH);
        const std::filesystem::path seedIni = std::filesystem::path(modulePath).parent_path() / L"MafiaDEWheel.ini";
        if (std::filesystem::exists(seedIni, ec)) {
            std::filesystem::copy_file(seedIni, targetIni, std::filesystem::copy_options::skip_existing, ec);
        }
    }

    g_iniPath = targetIni.wstring();
    Core::Logger::Info("Config INI path initialized.");

    // Default raw range for steering is centered (-32768..32767 or 0..65535 depending on DirectInput range)
    g_config.axes[static_cast<size_t>(AxisRole::Steering)].rawMin = 0;
    g_config.axes[static_cast<size_t>(AxisRole::Steering)].rawMax = 65535;
    Load();
}

ModConfig& ConfigManager::Get() {
    return g_config;
}

std::wstring ConfigManager::GetIniPath() {
    return g_iniPath;
}

bool ConfigManager::Load() {
    std::lock_guard<std::mutex> lock(g_cfgMutex);
    if (g_iniPath.empty()) {
        return false;
    }

    g_config.enabled = ReadBool(L"General", L"Enabled", true);
    g_config.wheelRotationDegrees = ReadFloat(L"General", L"WheelRotationDegrees", 900.0f);
    g_config.steeringSensitivity = 1.00f;
    g_config.overrideAutoCountersteer = ReadBool(L"General", L"OverrideAutoCountersteer", true);
    g_config.useHShifter = ReadBool(L"General", L"UseHShifter", true);
    g_config.useClutch = ReadBool(L"General", L"UseClutch", true);
    g_config.autoHeelToe = ReadBool(L"General", L"AutoHeelToe", false);

    g_config.ffbEnabled = ReadBool(L"ForceFeedback", L"Enabled", true);
    g_config.invertFfb = ReadBool(L"ForceFeedback", L"InvertFFB", false);
    g_config.masterGain = ReadFloat(L"ForceFeedback", L"MasterGain", 1.25f);
    g_config.mechanicalGain = ReadFloat(L"ForceFeedback", L"MechanicalGain", 1.00f);
    g_config.pneumaticGain = ReadFloat(L"ForceFeedback", L"PneumaticGain", 1.00f);
    g_config.loadSensitivity = ReadFloat(L"ForceFeedback", L"LoadSensitivity", 0.65f);
    g_config.damperGain = ReadFloat(L"ForceFeedback", L"DamperGain", 0.25f);
    g_config.surfaceGain = ReadFloat(L"ForceFeedback", L"SurfaceGain", 0.40f);
    g_config.collisionGain = ReadFloat(L"ForceFeedback", L"CollisionGain", 0.80f);
    g_config.useVehiclePhysicsProfile = ReadBool(L"ForceFeedback", L"UseVehiclePhysicsProfile", true);
    g_config.minForce = ReadFloat(L"ForceFeedback", L"MinForce", 0.045f);
    g_config.ffbSmoothing = ReadFloat(L"ForceFeedback", L"Smoothing", 150.0f);
    g_config.gforceCoef = ReadFloat(L"ForceFeedback", L"GForceCoef", 0.15f);
    g_config.softlockGain = ReadFloat(L"ForceFeedback", L"SoftlockGain", 0.75f);
    g_config.massFfbScale = ReadFloat(L"ForceFeedback", L"MassFfbScale", 1.00f);
    g_config.casterScale = ReadFloat(L"ForceFeedback", L"CasterScale", 1.00f);
    g_config.tyreStiffnessScale = ReadFloat(L"ForceFeedback", L"TyreStiffnessScale", 1.00f);
    g_config.suspensionBumpScale = ReadFloat(L"ForceFeedback", L"SuspensionBumpScale", 1.00f);
    g_config.gripLimitVibGain = ReadFloat(L"ForceFeedback", L"GripLimitVibGain", 1.00f);
    g_config.starterDamageGain = ReadFloat(L"ForceFeedback", L"StarterDamageGain", 1.00f);
    g_config.steeringLockType = ReadInt(L"General", L"SteeringLockType", 2);
    g_config.adaptiveUsbRate = ReadBool(L"ForceFeedback", L"AdaptiveUsbRate", true);
    g_config.useLutCurve = ReadBool(L"ForceFeedback", L"UseLutCurve", false);
    g_config.pureConstantForceFfb = ReadBool(L"ForceFeedback", L"PureConstantForce", false);
    g_config.softGroundDragGain = ReadFloat(L"ForceFeedback", L"SoftGroundDragGain", 1.00f);
    g_config.brakeInputSplit = ReadFloat(L"Pedals", L"BrakeInputSplit", 1.00f);
    g_config.brakeSplitCoef = ReadFloat(L"Pedals", L"BrakeSplitCoef", 1.00f);
    g_config.brakeDelayMs = ReadFloat(L"Pedals", L"BrakeDelayMs", 0.0f);
    g_config.throttleMapGain = ReadFloat(L"Pedals", L"ThrottleMapGain", 0.00f);

    wchar_t wGuid[128]{};
    GetPrivateProfileStringW(L"Devices", L"FfbWheelGuid", L"", wGuid, 128, g_iniPath.c_str());
    char uGuid[128]{};
    WideCharToMultiByte(CP_UTF8, 0, wGuid, -1, uGuid, 128, nullptr, nullptr);
    g_config.ffbDeviceGuid = uGuid;

    for (size_t i = 0; i < static_cast<size_t>(AxisRole::Count); ++i) {
        const auto role = static_cast<AxisRole>(i);
        const std::wstring sec = L"Axis_" + ToWide(ModConfig::AxisRoleName(role));
        AxisBinding& b = g_config.axes[i];

        wchar_t wDev[128]{};
        GetPrivateProfileStringW(sec.c_str(), L"DeviceGuid", L"", wDev, 128, g_iniPath.c_str());
        char uDev[128]{};
        WideCharToMultiByte(CP_UTF8, 0, wDev, -1, uDev, 128, nullptr, nullptr);
        b.deviceGuid = uDev;

        b.axisIndex = ReadInt(sec.c_str(), L"AxisIndex", -1);
        b.invert = ReadBool(sec.c_str(), L"Invert", false);
        b.rawMin = ReadInt(sec.c_str(), L"RawMin", 0);
        b.rawMax = ReadInt(sec.c_str(), L"RawMax", 65535);
        b.insideDeadzone = ReadFloat(sec.c_str(), L"InsideDeadzone", 0.02f);
        b.outsideDeadzone = ReadFloat(sec.c_str(), L"OutsideDeadzone", 0.0f);
        b.linearity = ReadFloat(sec.c_str(), L"Linearity", 1.0f);
    }

    for (size_t i = 0; i < static_cast<size_t>(ButtonRole::Count); ++i) {
        const auto role = static_cast<ButtonRole>(i);
        const std::wstring sec = L"Button_" + ToWide(ModConfig::ButtonRoleName(role));
        ButtonBinding& b = g_config.buttons[i];

        wchar_t wDev[128]{};
        GetPrivateProfileStringW(sec.c_str(), L"DeviceGuid", L"", wDev, 128, g_iniPath.c_str());
        char uDev[128]{};
        WideCharToMultiByte(CP_UTF8, 0, wDev, -1, uDev, 128, nullptr, nullptr);
        b.deviceGuid = uDev;
        b.buttonIndex = ReadInt(sec.c_str(), L"ButtonIndex", -1);
    }

    g_config.defaultProfile.steeringLockDegrees = ReadFloat(L"DefaultProfile", L"SteeringLockDegrees", 35.0f);
    g_config.defaultProfile.wheelRotationDegrees = g_config.wheelRotationDegrees;
    g_config.defaultProfile.ffbMultiplier = ReadFloat(L"DefaultProfile", L"FfbMultiplier", 1.00f);
    g_config.defaultProfile.maxGears = ReadInt(L"DefaultProfile", L"MaxGears", 3);

    Core::Logger::Info("Config loaded from INI.");
    return true;
}

bool ConfigManager::Save() {
    std::lock_guard<std::mutex> lock(g_cfgMutex);
    if (g_iniPath.empty()) {
        return false;
    }

    WriteBool(L"General", L"Enabled", g_config.enabled);
    WriteFloat(L"General", L"WheelRotationDegrees", g_config.wheelRotationDegrees);
    WriteFloat(L"General", L"SteeringSensitivity", g_config.steeringSensitivity);
    WriteBool(L"General", L"OverrideAutoCountersteer", g_config.overrideAutoCountersteer);
    WriteBool(L"General", L"UseHShifter", g_config.useHShifter);
    WriteBool(L"General", L"UseClutch", g_config.useClutch);
    WriteBool(L"General", L"AutoHeelToe", g_config.autoHeelToe);

    WriteBool(L"ForceFeedback", L"Enabled", g_config.ffbEnabled);
    WriteBool(L"ForceFeedback", L"InvertFFB", g_config.invertFfb);
    WriteFloat(L"ForceFeedback", L"MasterGain", g_config.masterGain);
    WriteFloat(L"ForceFeedback", L"MechanicalGain", g_config.mechanicalGain);
    WriteFloat(L"ForceFeedback", L"PneumaticGain", g_config.pneumaticGain);
    WriteFloat(L"ForceFeedback", L"LoadSensitivity", g_config.loadSensitivity);
    WriteFloat(L"ForceFeedback", L"DamperGain", g_config.damperGain);
    WriteFloat(L"ForceFeedback", L"SurfaceGain", g_config.surfaceGain);
    WriteFloat(L"ForceFeedback", L"CollisionGain", g_config.collisionGain);
    WriteBool(L"ForceFeedback", L"UseVehiclePhysicsProfile", g_config.useVehiclePhysicsProfile);
    WriteFloat(L"ForceFeedback", L"MinForce", g_config.minForce);
    WriteFloat(L"ForceFeedback", L"Smoothing", g_config.ffbSmoothing);
    WriteFloat(L"ForceFeedback", L"GForceCoef", g_config.gforceCoef);
    WriteFloat(L"ForceFeedback", L"SoftlockGain", g_config.softlockGain);
    WriteFloat(L"ForceFeedback", L"MassFfbScale", g_config.massFfbScale);
    WriteFloat(L"ForceFeedback", L"CasterScale", g_config.casterScale);
    WriteFloat(L"ForceFeedback", L"TyreStiffnessScale", g_config.tyreStiffnessScale);
    WriteFloat(L"ForceFeedback", L"SuspensionBumpScale", g_config.suspensionBumpScale);
    WriteFloat(L"ForceFeedback", L"GripLimitVibGain", g_config.gripLimitVibGain);
    WriteFloat(L"ForceFeedback", L"StarterDamageGain", g_config.starterDamageGain);
    WriteInt(L"General", L"SteeringLockType", g_config.steeringLockType);
    WriteBool(L"ForceFeedback", L"AdaptiveUsbRate", g_config.adaptiveUsbRate);
    WriteBool(L"ForceFeedback", L"UseLutCurve", g_config.useLutCurve);
    WriteBool(L"ForceFeedback", L"PureConstantForce", g_config.pureConstantForceFfb);
    WriteFloat(L"ForceFeedback", L"SoftGroundDragGain", g_config.softGroundDragGain);
    WriteFloat(L"Pedals", L"BrakeInputSplit", g_config.brakeInputSplit);
    WriteFloat(L"Pedals", L"BrakeSplitCoef", g_config.brakeSplitCoef);
    WriteFloat(L"Pedals", L"BrakeDelayMs", g_config.brakeDelayMs);
    WriteFloat(L"Pedals", L"ThrottleMapGain", g_config.throttleMapGain);

    WriteString(L"Devices", L"FfbWheelGuid", g_config.ffbDeviceGuid);

    for (size_t i = 0; i < static_cast<size_t>(AxisRole::Count); ++i) {
        const auto role = static_cast<AxisRole>(i);
        const std::wstring sec = L"Axis_" + ToWide(ModConfig::AxisRoleName(role));
        const AxisBinding& b = g_config.axes[i];
        WriteString(sec.c_str(), L"DeviceGuid", b.deviceGuid);
        WriteInt(sec.c_str(), L"AxisIndex", b.axisIndex);
        WriteBool(sec.c_str(), L"Invert", b.invert);
        WriteInt(sec.c_str(), L"RawMin", b.rawMin);
        WriteInt(sec.c_str(), L"RawMax", b.rawMax);
        WriteFloat(sec.c_str(), L"InsideDeadzone", b.insideDeadzone);
        WriteFloat(sec.c_str(), L"OutsideDeadzone", b.outsideDeadzone);
        WriteFloat(sec.c_str(), L"Linearity", b.linearity);
    }

    for (size_t i = 0; i < static_cast<size_t>(ButtonRole::Count); ++i) {
        const auto role = static_cast<ButtonRole>(i);
        const std::wstring sec = L"Button_" + ToWide(ModConfig::ButtonRoleName(role));
        const ButtonBinding& b = g_config.buttons[i];
        WriteString(sec.c_str(), L"DeviceGuid", b.deviceGuid);
        WriteInt(sec.c_str(), L"ButtonIndex", b.buttonIndex);
    }

    WriteFloat(L"DefaultProfile", L"SteeringLockDegrees", g_config.defaultProfile.steeringLockDegrees);
    WriteFloat(L"DefaultProfile", L"FfbMultiplier", g_config.defaultProfile.ffbMultiplier);
    WriteInt(L"DefaultProfile", L"MaxGears", g_config.defaultProfile.maxGears);

    Core::Logger::Info("Config saved to INI.");
    return true;
}

} // namespace MafiaWheel::Config
