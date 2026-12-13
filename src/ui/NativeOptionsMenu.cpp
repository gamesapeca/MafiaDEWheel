#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "NativeOptionsMenu.hpp"
#include "MenuOptionsAbcPatcher.hpp"
#include "Dx11Overlay.hpp"
#include "config/Config.hpp"
#include "core/Logger.hpp"
#include "input/DirectInputWheel.hpp"

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>
#include <MinHook.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace MafiaWheel::UI {

namespace {

// Exact binary layout of Scaleform::File (21 virtual slots, verified against mafiadefinitiveedition.exe)
class ScaleformFileBase {
public:
    virtual ~ScaleformFileBase() = default;                                       // +0x00 [0]
    virtual const char* GetFilePath() = 0;                                        // +0x08 [1]
    virtual bool IsValid() = 0;                                                   // +0x10 [2]
    virtual bool IsWritable() = 0;                                                // +0x18 [3]
    virtual int Tell() = 0;                                                       // +0x20 [4]
    virtual int64_t LTell() = 0;                                                  // +0x28 [5]
    virtual int GetLength() = 0;                                                  // +0x30 [6]
    virtual int64_t LGetLength() = 0;                                             // +0x38 [7]
    virtual int GetErrorCode() = 0;                                               // +0x40 [8]
    virtual int Write(const uint8_t* buf, int numBytes) = 0;                      // +0x48 [9]
    virtual int Read(uint8_t* buf, int numBytes) = 0;                             // +0x50 [10]
    virtual int SkipBytes(int numBytes) = 0;                                      // +0x58 [11]
    virtual int BytesAvailable() = 0;                                             // +0x60 [12]
    virtual bool Flush() = 0;                                                     // +0x68 [13]
    virtual int Seek(int offset, int origin) = 0;                                 // +0x70 [14]
    virtual int64_t LSeek(int64_t offset, int origin) = 0;                        // +0x78 [15]
    virtual int SeekToBegin() = 0;                                                // +0x80 [16]
    virtual bool ChangeSize(int newSize) = 0;                                     // +0x88 [17]
    virtual int CopyFromStream(ScaleformFileBase* stream, int byteSize) = 0;      // +0x90 [18]
    virtual bool Close() = 0;                                                     // +0x98 [19]
    virtual bool CloseCancel() = 0;                                               // +0xA0 [20]

    volatile LONG refCount = 1;                                                   // +0x08
    uint32_t pad0C = 0;
};
static_assert(offsetof(ScaleformFileBase, refCount) == 8, "Scaleform::File RefCount must be at +0x08");

class InMemoryGfxFile final : public ScaleformFileBase {
public:
    InMemoryGfxFile(std::vector<uint8_t> data, std::string path)
        : m_data(std::move(data)), m_path(std::move(path)) {
        refCount = 1;
    }

    ~InMemoryGfxFile() override = default;

    const char* GetFilePath() override { return m_path.c_str(); }
    bool IsValid() override { return !m_closed && !m_data.empty(); }
    bool IsWritable() override { return false; }
    int Tell() override { return static_cast<int>(m_pos); }
    int64_t LTell() override { return static_cast<int64_t>(m_pos); }
    int GetLength() override { return static_cast<int>(m_data.size()); }
    int64_t LGetLength() override { return static_cast<int64_t>(m_data.size()); }
    int GetErrorCode() override { return 0; }
    int Write(const uint8_t*, int) override { return -1; }

    int Read(uint8_t* buf, int numBytes) override {
        if (m_closed || !buf || numBytes <= 0 || m_pos >= m_data.size()) return 0;
        const size_t avail = m_data.size() - m_pos;
        const size_t toRead = std::min(avail, static_cast<size_t>(numBytes));
        std::memcpy(buf, m_data.data() + m_pos, toRead);
        m_pos += toRead;
        return static_cast<int>(toRead);
    }

    int SkipBytes(int numBytes) override {
        if (m_closed || numBytes <= 0 || m_pos >= m_data.size()) return 0;
        const size_t avail = m_data.size() - m_pos;
        const size_t step = std::min(avail, static_cast<size_t>(numBytes));
        m_pos += step;
        return static_cast<int>(step);
    }

    int BytesAvailable() override {
        if (m_closed || m_pos >= m_data.size()) return 0;
        return static_cast<int>(m_data.size() - m_pos);
    }

    bool Flush() override { return true; }

    int Seek(int offset, int origin) override {
        return static_cast<int>(LSeek(static_cast<int64_t>(offset), origin));
    }

    int64_t LSeek(int64_t offset, int origin) override {
        if (m_closed) return -1;
        int64_t target = 0;
        if (origin == 0) target = offset;                                     // SEEK_SET
        else if (origin == 1) target = static_cast<int64_t>(m_pos) + offset;  // SEEK_CUR
        else if (origin == 2) target = static_cast<int64_t>(m_data.size()) + offset; // SEEK_END
        else return -1;

        if (target < 0) target = 0;
        if (target > static_cast<int64_t>(m_data.size())) target = static_cast<int64_t>(m_data.size());
        m_pos = static_cast<size_t>(target);
        return target;
    }

    int SeekToBegin() override {
        return Seek(0, 0);
    }

    bool ChangeSize(int) override { return false; }

    int CopyFromStream(ScaleformFileBase*, int) override { return -1; }

    bool Close() override {
        m_closed = true;
        return true;
    }

    bool CloseCancel() override {
        return false;
    }

private:
    std::vector<uint8_t> m_data;
    std::string m_path;
    size_t m_pos = 0;
    bool m_closed = false;
};

void ReleaseScaleformFile(ScaleformFileBase* file) {
    if (!file) return;
    if (InterlockedExchangeAdd(&file->refCount, -1) == 1) {
        using DeletingDtorFn = void(__fastcall*)(ScaleformFileBase*, int);
        auto** vtable = *reinterpret_cast<void***>(file);
        if (vtable && vtable[0]) {
            auto dtor = reinterpret_cast<DeletingDtorFn>(vtable[0]);
            dtor(file, 1);
        }
    }
}

// Exact binary layout of Scaleform::GFx::AS3::ASStringNode & Value (0x20 bytes)
struct ASStringNode {
    const char* pData;      // +0x00
    void* pManager;         // +0x08
    ASStringNode* pLower;   // +0x10
    uint32_t refCount;      // +0x18
    uint32_t hashFlags;     // +0x1C
    uint32_t size;          // +0x20
};

struct alignas(8) AS3Value {
    uint32_t flags;         // +0x00: low 5 bits = Kind (0=Undef,1=Bool,2=Int,3=UInt,4=Number,10=String)
    uint32_t pad04;         // +0x04
    void* bonus;            // +0x08
    union {
        uint8_t vBool;
        int32_t vInt;
        uint32_t vUInt;
        double vNumber;
        ASStringNode* vStr;
        uint64_t vRaw;
    };                      // +0x10
    uint64_t pad18;         // +0x18
};
static_assert(sizeof(AS3Value) == 0x20, "Scaleform AS3Value must be 0x20 bytes");

using BeginSwfLoadingFn = bool(__fastcall*)(void* loadProcess, ScaleformFileBase* pfile);
using ExternalInterfaceCallFn = void(__fastcall*)(void* self, AS3Value* result, uint32_t argc, const AS3Value* argv);
using ValueReleaseFn = void(__fastcall*)(AS3Value* val);

BeginSwfLoadingFn g_origBeginSwfLoading = nullptr;
ExternalInterfaceCallFn g_origExtCall = nullptr;
void* g_beginSwfTarget = nullptr;
void* g_extCallTarget = nullptr;
ValueReleaseFn g_valueReleaseWeak = nullptr;
ValueReleaseFn g_valueReleaseStrong = nullptr;
bool g_hooked = false;

constexpr std::array<float, 7> kWheelRotations = {
    270.0f, 360.0f, 450.0f, 540.0f, 720.0f, 900.0f, 1080.0f
};

// Unique AOBs in mafiadefinitiveedition.exe
// Scaleform::GFx::LoadProcess::BeginSWFLoading(Scaleform::File*)
constexpr uint8_t kBeginSwfPattern[] = {
    0x40, 0x53, 0x48, 0x83, 0xEC, 0x30, 0x48, 0x8B, 0x41, 0x18,
    0x48, 0x8B, 0xD9, 0x48, 0x83, 0xC1, 0x50, 0xC6, 0x44, 0x24,
    0x28, 0x01, 0x4C, 0x8B, 0x50, 0x20, 0x4C, 0x8B, 0x48, 0x40
};

constexpr uint8_t kExtCallPattern[] = {
    0x4C, 0x8B, 0xDC, 0x49, 0x89, 0x5B, 0x20, 0x55, 0x57, 0x41,
    0x54, 0x41, 0x56, 0x41, 0x57, 0x48, 0x81, 0xEC, 0x20, 0x02,
    0x00, 0x00, 0x48, 0x8B, 0x41, 0x28, 0x48, 0x8B, 0xE9, 0x49,
    0x8B, 0xF9
};

void* ScanUniqueBytes(const uint8_t* pattern, size_t patternLen) {
    HMODULE mod = GetModuleHandleW(nullptr);
    if (!mod) return nullptr;
    auto* base = reinterpret_cast<const uint8_t*>(mod);
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) return nullptr;
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) return nullptr;

    const IMAGE_SECTION_HEADER* sec = IMAGE_FIRST_SECTION(nt);
    void* match = nullptr;
    size_t matchCount = 0;

    for (WORD i = 0; i < nt->FileHeader.NumberOfSections; ++i, ++sec) {
        if ((sec->Characteristics & IMAGE_SCN_MEM_EXECUTE) == 0) continue;
        const size_t sz = std::max<size_t>(sec->Misc.VirtualSize, sec->SizeOfRawData);
        if (sz < patternLen) continue;
        const uint8_t* start = base + sec->VirtualAddress;
        const uint8_t* end = start + sz - patternLen;
        for (const uint8_t* p = start; p <= end; ++p) {
            if (*p == pattern[0] && std::memcmp(p, pattern, patternLen) == 0) {
                match = const_cast<uint8_t*>(p);
                ++matchCount;
                if (matchCount > 1) return nullptr;
            }
        }
    }
    return matchCount == 1 ? match : nullptr;
}

void ResolveValueReleaseHelpers(void* extCallAddr) {
    g_valueReleaseWeak = nullptr;
    g_valueReleaseStrong = nullptr;
    if (!extCallAddr) return;
    const auto* fn = reinterpret_cast<const uint8_t*>(extCallAddr);
    // Look for the exact tail release sequence inside ExternalInterface::call (+0x1F0..+0x218):
    // 49 8B CE 74 0B E8 <rel32 weak> 41 83 26 E0 EB .. E8 <rel32 strong>
    for (size_t off = 0x1D0; off <= 0x208; ++off) {
        if (fn[off] == 0x49 && fn[off + 1] == 0x8B && fn[off + 2] == 0xCE &&
            fn[off + 3] == 0x74 && fn[off + 4] == 0x0B && fn[off + 5] == 0xE8 &&
            fn[off + 16] == 0xE8) {
            int32_t relWeak = 0;
            int32_t relStrong = 0;
            std::memcpy(&relWeak, fn + off + 6, 4);
            std::memcpy(&relStrong, fn + off + 17, 4);
            g_valueReleaseWeak = reinterpret_cast<ValueReleaseFn>(
                const_cast<uint8_t*>(fn + off + 10 + relWeak));
            g_valueReleaseStrong = reinterpret_cast<ValueReleaseFn>(
                const_cast<uint8_t*>(fn + off + 21 + relStrong));
            return;
        }
    }
}

void ClearAs3Result(AS3Value* result) {
    if (!result) return;
    const uint32_t f = result->flags;
    if ((f & 0x1Fu) > 9u) {
        if ((f >> 9) & 1u) {
            if (g_valueReleaseWeak) g_valueReleaseWeak(result);
        } else {
            if (g_valueReleaseStrong) g_valueReleaseStrong(result);
        }
    }
    result->flags &= 0xFFFFFFE0u;
    result->vRaw = 0;
}

void SetAs3Int(AS3Value* result, int32_t val) {
    if (!result) return;
    ClearAs3Result(result);
    result->flags = (result->flags & 0xFFFFFFE0u) | 2u; // kInt
    result->vInt = val;
}

void SetAs3Number(AS3Value* result, double val) {
    if (!result) return;
    ClearAs3Result(result);
    result->flags = (result->flags & 0xFFFFFFE0u) | 4u; // kNumber
    result->vNumber = val;
}

bool TryReadAs3String(const AS3Value& v, std::string& out) {
    if ((v.flags & 0x1Fu) != 10u || !v.vStr) return false;
    if (v.vStr->size == 0 || !v.vStr->pData) {
        out.clear();
        return true;
    }
    out.assign(v.vStr->pData, v.vStr->size);
    return true;
}

bool TryReadAs3Number(const AS3Value& v, double& out) {
    switch (v.flags & 0x1Fu) {
        case 1u: out = v.vBool ? 1.0 : 0.0; return true;
        case 2u: out = static_cast<double>(v.vInt); return true;
        case 3u: out = static_cast<double>(v.vUInt); return true;
        case 4u: out = v.vNumber; return true;
        default: return false;
    }
}

int RotationToIndex(float deg) {
    int bestIdx = 5; // 900 deg default
    float bestDiff = 1e9f;
    for (size_t i = 0; i < kWheelRotations.size(); ++i) {
        const float d = std::fabs(deg - kWheelRotations[i]);
        if (d < bestDiff) {
            bestDiff = d;
            bestIdx = static_cast<int>(i);
        }
    }
    return bestIdx;
}

void HandleWheelGet(const std::string& key, AS3Value* result) {
    const auto& cfg = Config::ConfigManager::Get();
    auto& steerAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Steering)];
    auto& throtAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Throttle)];
    auto& brakeAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Brake)];
    auto& clutchAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Clutch)];
    auto& hbAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Handbrake)];

    if (key == "enabled")                       SetAs3Int(result, cfg.enabled ? 1 : 0);
    else if (key == "wheelRotationDegrees")     SetAs3Int(result, RotationToIndex(cfg.wheelRotationDegrees));
    else if (key == "steeringLockType")         SetAs3Int(result, std::clamp(cfg.steeringLockType, 0, 3));
    else if (key == "overrideAutoCountersteer") SetAs3Int(result, cfg.overrideAutoCountersteer ? 1 : 0);
    else if (key == "axis_steer_invert")        SetAs3Int(result, steerAx.invert ? 1 : 0);
    else if (key == "axis_steer_insideDz")      SetAs3Number(result, std::clamp(steerAx.insideDeadzone, 0.00f, 0.25f));
    else if (key == "axis_steer_outsideDz")     SetAs3Number(result, std::clamp(steerAx.outsideDeadzone, 0.00f, 0.30f));
    else if (key == "axis_steer_linearity")     SetAs3Number(result, std::clamp(steerAx.linearity, 0.25f, 3.00f));
    else if (key == "useHShifter")              SetAs3Int(result, cfg.useHShifter ? 1 : 0);
    else if (key == "useClutch")                SetAs3Int(result, cfg.useClutch ? 1 : 0);
    else if (key == "autoHeelToe")              SetAs3Int(result, cfg.autoHeelToe ? 1 : 0);
    else if (key == "axis_handbrake_invert")    SetAs3Int(result, hbAx.invert ? 1 : 0);
    else if (key == "throttleMapGain")          SetAs3Number(result, std::clamp(cfg.throttleMapGain, 0.00f, 1.00f));
    else if (key == "axis_throttle_invert")     SetAs3Int(result, throtAx.invert ? 1 : 0);
    else if (key == "axis_throttle_insideDz")   SetAs3Number(result, std::clamp(throtAx.insideDeadzone, 0.00f, 0.25f));
    else if (key == "axis_throttle_linearity")  SetAs3Number(result, std::clamp(throtAx.linearity, 0.25f, 3.00f));
    else if (key == "brakeInputSplit")          SetAs3Number(result, std::clamp(cfg.brakeInputSplit, 0.30f, 1.00f));
    else if (key == "brakeSplitCoef")           SetAs3Number(result, std::clamp(cfg.brakeSplitCoef, 0.70f, 2.00f));
    else if (key == "brakeDelayMs")             SetAs3Number(result, std::clamp(cfg.brakeDelayMs, 0.0f, 80.0f));
    else if (key == "axis_brake_invert")        SetAs3Int(result, brakeAx.invert ? 1 : 0);
    else if (key == "axis_brake_insideDz")      SetAs3Number(result, std::clamp(brakeAx.insideDeadzone, 0.00f, 0.25f));
    else if (key == "axis_brake_linearity")     SetAs3Number(result, std::clamp(brakeAx.linearity, 0.25f, 3.00f));
    else if (key == "axis_clutch_invert")       SetAs3Int(result, clutchAx.invert ? 1 : 0);
    else if (key == "axis_clutch_insideDz")     SetAs3Number(result, std::clamp(clutchAx.insideDeadzone, 0.00f, 0.25f));
    else if (key == "ffbEnabled")               SetAs3Int(result, cfg.ffbEnabled ? 1 : 0);
    else if (key == "invertFfb")                SetAs3Int(result, cfg.invertFfb ? 1 : 0);
    else if (key == "masterGain")               SetAs3Number(result, std::clamp(cfg.masterGain, 0.10f, 2.50f));
    else if (key == "useVehiclePhysicsProfile") SetAs3Int(result, cfg.useVehiclePhysicsProfile ? 1 : 0);
    else if (key == "mechanicalGain")           SetAs3Number(result, std::clamp(cfg.mechanicalGain, 0.00f, 2.00f));
    else if (key == "pneumaticGain")            SetAs3Number(result, std::clamp(cfg.pneumaticGain, 0.00f, 2.00f));
    else if (key == "loadSensitivity")          SetAs3Number(result, std::clamp(cfg.loadSensitivity, 0.00f, 1.50f));
    else if (key == "gforceCoef")               SetAs3Number(result, std::clamp(cfg.gforceCoef, 0.00f, 1.00f));
    else if (key == "massFfbScale")             SetAs3Number(result, std::clamp(cfg.massFfbScale, 0.50f, 2.00f));
    else if (key == "casterScale")              SetAs3Number(result, std::clamp(cfg.casterScale, 0.50f, 2.00f));
    else if (key == "tyreStiffnessScale")       SetAs3Number(result, std::clamp(cfg.tyreStiffnessScale, 0.50f, 2.00f));
    else if (key == "damperGain")               SetAs3Number(result, std::clamp(cfg.damperGain, 0.00f, 1.00f));
    else if (key == "surfaceGain")              SetAs3Number(result, std::clamp(cfg.surfaceGain, 0.00f, 1.50f));
    else if (key == "suspensionBumpScale")      SetAs3Number(result, std::clamp(cfg.suspensionBumpScale, 0.00f, 2.50f));
    else if (key == "collisionGain")            SetAs3Number(result, std::clamp(cfg.collisionGain, 0.00f, 1.50f));
    else if (key == "softGroundDragGain")       SetAs3Number(result, std::clamp(cfg.softGroundDragGain, 0.00f, 2.00f));
    else if (key == "starterDamageGain")        SetAs3Number(result, std::clamp(cfg.starterDamageGain, 0.00f, 2.50f));
    else if (key == "ffbSmoothing")             SetAs3Number(result, std::clamp(cfg.ffbSmoothing, 20.0f, 450.0f));
    else if (key == "softlockGain")             SetAs3Number(result, std::clamp(cfg.softlockGain, 0.00f, 1.00f));
    else if (key == "minForce")                 SetAs3Number(result, std::clamp(cfg.minForce, 0.00f, 0.25f));
    else if (key == "pureConstantForceFfb")     SetAs3Int(result, cfg.pureConstantForceFfb ? 1 : 0);
    else if (key == "adaptiveUsbRate")          SetAs3Int(result, cfg.adaptiveUsbRate ? 1 : 0);
    else if (key == "useLutCurve")              SetAs3Int(result, cfg.useLutCurve ? 1 : 0);
    else if (key == "recordTelemetry")          SetAs3Int(result, cfg.recordTelemetry ? 1 : 0);
    else                                        SetAs3Int(result, 0);
}

void HandleWheelSet(const std::string& key, double val) {
    auto& cfg = Config::ConfigManager::Get();
    auto& steerAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Steering)];
    auto& throtAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Throttle)];
    auto& brakeAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Brake)];
    auto& clutchAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Clutch)];
    auto& hbAx = cfg.axes[static_cast<size_t>(Config::AxisRole::Handbrake)];
    const int iv = static_cast<int>(std::llround(val));
    const float fv = static_cast<float>(val);

    if (key == "enabled")                       cfg.enabled = (iv != 0);
    else if (key == "wheelRotationDegrees") {
        const int idx = std::clamp(iv, 0, static_cast<int>(kWheelRotations.size()) - 1);
        cfg.wheelRotationDegrees = kWheelRotations[static_cast<size_t>(idx)];
        cfg.defaultProfile.wheelRotationDegrees = cfg.wheelRotationDegrees;
    }
    else if (key == "steeringLockType")         cfg.steeringLockType = std::clamp(iv, 0, 3);
    else if (key == "overrideAutoCountersteer") cfg.overrideAutoCountersteer = (iv != 0);
    else if (key == "axis_steer_invert")        steerAx.invert = (iv != 0);
    else if (key == "axis_steer_insideDz")      steerAx.insideDeadzone = std::clamp(fv, 0.00f, 0.25f);
    else if (key == "axis_steer_outsideDz")     steerAx.outsideDeadzone = std::clamp(fv, 0.00f, 0.30f);
    else if (key == "axis_steer_linearity")     steerAx.linearity = std::clamp(fv, 0.25f, 3.00f);
    else if (key == "useHShifter")              cfg.useHShifter = (iv != 0);
    else if (key == "useClutch")                cfg.useClutch = (iv != 0);
    else if (key == "autoHeelToe")              cfg.autoHeelToe = (iv != 0);
    else if (key == "axis_handbrake_invert")    hbAx.invert = (iv != 0);
    else if (key == "throttleMapGain")          cfg.throttleMapGain = std::clamp(fv, 0.00f, 1.00f);
    else if (key == "axis_throttle_invert")     throtAx.invert = (iv != 0);
    else if (key == "axis_throttle_insideDz")   throtAx.insideDeadzone = std::clamp(fv, 0.00f, 0.25f);
    else if (key == "axis_throttle_linearity")  throtAx.linearity = std::clamp(fv, 0.25f, 3.00f);
    else if (key == "brakeInputSplit")          cfg.brakeInputSplit = std::clamp(fv, 0.30f, 1.00f);
    else if (key == "brakeSplitCoef")           cfg.brakeSplitCoef = std::clamp(fv, 0.70f, 2.00f);
    else if (key == "brakeDelayMs")             cfg.brakeDelayMs = std::clamp(fv, 0.0f, 80.0f);
    else if (key == "axis_brake_invert")        brakeAx.invert = (iv != 0);
    else if (key == "axis_brake_insideDz")      brakeAx.insideDeadzone = std::clamp(fv, 0.00f, 0.25f);
    else if (key == "axis_brake_linearity")     brakeAx.linearity = std::clamp(fv, 0.25f, 3.00f);
    else if (key == "axis_clutch_invert")       clutchAx.invert = (iv != 0);
    else if (key == "axis_clutch_insideDz")     clutchAx.insideDeadzone = std::clamp(fv, 0.00f, 0.25f);
    else if (key == "ffbEnabled")               cfg.ffbEnabled = (iv != 0);
    else if (key == "invertFfb")                cfg.invertFfb = (iv != 0);
    else if (key == "masterGain")               cfg.masterGain = std::clamp(fv, 0.10f, 2.50f);
    else if (key == "useVehiclePhysicsProfile") cfg.useVehiclePhysicsProfile = (iv != 0);
    else if (key == "mechanicalGain")           cfg.mechanicalGain = std::clamp(fv, 0.00f, 2.00f);
    else if (key == "pneumaticGain")            cfg.pneumaticGain = std::clamp(fv, 0.00f, 2.00f);
    else if (key == "loadSensitivity")          cfg.loadSensitivity = std::clamp(fv, 0.00f, 1.50f);
    else if (key == "gforceCoef")               cfg.gforceCoef = std::clamp(fv, 0.00f, 1.00f);
    else if (key == "massFfbScale")             cfg.massFfbScale = std::clamp(fv, 0.50f, 2.00f);
    else if (key == "casterScale")              cfg.casterScale = std::clamp(fv, 0.50f, 2.00f);
    else if (key == "tyreStiffnessScale")       cfg.tyreStiffnessScale = std::clamp(fv, 0.50f, 2.00f);
    else if (key == "damperGain")               cfg.damperGain = std::clamp(fv, 0.00f, 1.00f);
    else if (key == "surfaceGain")              cfg.surfaceGain = std::clamp(fv, 0.00f, 1.50f);
    else if (key == "suspensionBumpScale")      cfg.suspensionBumpScale = std::clamp(fv, 0.00f, 2.50f);
    else if (key == "collisionGain")            cfg.collisionGain = std::clamp(fv, 0.00f, 1.50f);
    else if (key == "softGroundDragGain")       cfg.softGroundDragGain = std::clamp(fv, 0.00f, 2.00f);
    else if (key == "starterDamageGain")        cfg.starterDamageGain = std::clamp(fv, 0.00f, 2.50f);
    else if (key == "ffbSmoothing")             cfg.ffbSmoothing = std::clamp(fv, 20.0f, 450.0f);
    else if (key == "softlockGain")             cfg.softlockGain = std::clamp(fv, 0.00f, 1.00f);
    else if (key == "minForce")                 cfg.minForce = std::clamp(fv, 0.00f, 0.25f);
    else if (key == "pureConstantForceFfb")     cfg.pureConstantForceFfb = (iv != 0);
    else if (key == "adaptiveUsbRate")          cfg.adaptiveUsbRate = (iv != 0);
    else if (key == "useLutCurve")              cfg.useLutCurve = (iv != 0);
    else if (key == "recordTelemetry")          cfg.recordTelemetry = (iv != 0);
}

void HandleWheelReset() {
    auto& cfg = Config::ConfigManager::Get();
    Config::ModConfig defaults{};
    // Reset tuning parameters while preserving calibrated USB hardware bindings & axis invert
    cfg.enabled = defaults.enabled;
    cfg.wheelRotationDegrees = defaults.wheelRotationDegrees;
    cfg.steeringLockType = defaults.steeringLockType;
    cfg.overrideAutoCountersteer = defaults.overrideAutoCountersteer;
    cfg.useHShifter = defaults.useHShifter;
    cfg.useClutch = defaults.useClutch;
    cfg.autoHeelToe = defaults.autoHeelToe;
    cfg.ffbEnabled = defaults.ffbEnabled;
    cfg.invertFfb = defaults.invertFfb;
    cfg.masterGain = defaults.masterGain;
    cfg.mechanicalGain = defaults.mechanicalGain;
    cfg.pneumaticGain = defaults.pneumaticGain;
    cfg.loadSensitivity = defaults.loadSensitivity;
    cfg.damperGain = defaults.damperGain;
    cfg.surfaceGain = defaults.surfaceGain;
    cfg.collisionGain = defaults.collisionGain;
    cfg.useVehiclePhysicsProfile = defaults.useVehiclePhysicsProfile;
    cfg.minForce = defaults.minForce;
    cfg.ffbSmoothing = defaults.ffbSmoothing;
    cfg.gforceCoef = defaults.gforceCoef;
    cfg.softlockGain = defaults.softlockGain;
    cfg.massFfbScale = defaults.massFfbScale;
    cfg.casterScale = defaults.casterScale;
    cfg.tyreStiffnessScale = defaults.tyreStiffnessScale;
    cfg.suspensionBumpScale = defaults.suspensionBumpScale;
    cfg.starterDamageGain = defaults.starterDamageGain;
    cfg.softGroundDragGain = defaults.softGroundDragGain;
    cfg.brakeInputSplit = defaults.brakeInputSplit;
    cfg.brakeSplitCoef = defaults.brakeSplitCoef;
    cfg.brakeDelayMs = defaults.brakeDelayMs;
    cfg.throttleMapGain = defaults.throttleMapGain;
    cfg.pureConstantForceFfb = defaults.pureConstantForceFfb;
    cfg.adaptiveUsbRate = defaults.adaptiveUsbRate;
    cfg.useLutCurve = defaults.useLutCurve;
    cfg.recordTelemetry = false;
    cfg.defaultProfile.wheelRotationDegrees = cfg.wheelRotationDegrees;

    for (auto& ax : cfg.axes) {
        ax.insideDeadzone = 0.02f;
        ax.outsideDeadzone = 0.0f;
        ax.linearity = 1.0f;
    }

    Config::ConfigManager::Save();
    Core::Logger::Info("NativeOptionsMenu: wheel, pedal & FFB tuning reset to defaults (bindings preserved).");
}

bool ContainsCaseInsensitive(const char* haystack, const char* needle) {
    if (!haystack || !needle) return false;
    const size_t nLen = std::strlen(needle);
    if (nLen == 0) return true;
    for (const char* p = haystack; *p != '\0'; ++p) {
        size_t i = 0;
        while (i < nLen && p[i] != '\0') {
            char a = p[i];
            char b = needle[i];
            if (a >= 'A' && a <= 'Z') a = static_cast<char>(a + ('a' - 'A'));
            if (b >= 'A' && b <= 'Z') b = static_cast<char>(b + ('a' - 'A'));
            if (a != b) break;
            ++i;
        }
        if (i == nLen) return true;
    }
    return false;
}

bool __fastcall HookedBeginSwfLoading(void* loadProcess, ScaleformFileBase* pfile) {
    if (!pfile || !pfile->IsValid()) {
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    const char* rawPath = pfile->GetFilePath();
    if (!ContainsCaseInsensitive(rawPath, "menu_options.gfx")) {
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    const int origPos = pfile->Tell();
    uint8_t hdr[8]{};
    if (pfile->Read(hdr, 8) != 8) {
        pfile->Seek(origPos, 0);
        Core::Logger::Error("NativeOptionsMenu: failed to read header of '%s'.", rawPath);
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    const bool isUncompressedSwf =
        ((hdr[0] == 'G' && hdr[1] == 'F' && hdr[2] == 'X') ||
         (hdr[0] == 'F' && hdr[1] == 'W' && hdr[2] == 'S'));

    uint32_t swfLen = 0;
    std::memcpy(&swfLen, hdr + 4, 4);

    if (!isUncompressedSwf || swfLen < 100000u || swfLen > 8u * 1024u * 1024u) {
        pfile->Seek(origPos, 0);
        Core::Logger::Error("NativeOptionsMenu: unexpected SWF header on '%s' (%02X %02X %02X v%u, swfLen=%u).",
                            rawPath, hdr[0], hdr[1], hdr[2], hdr[3], swfLen);
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    // Read full uncompressed SWF using swfLen directly (custom VFS File::GetLength returns -1)
    std::vector<uint8_t> raw(swfLen);
    std::memcpy(raw.data(), hdr, 8);
    size_t totalRead = 8;
    while (totalRead < raw.size()) {
        const int chunk = pfile->Read(raw.data() + totalRead,
                                      static_cast<int>(raw.size() - totalRead));
        if (chunk <= 0) break;
        totalRead += static_cast<size_t>(chunk);
    }

    if (totalRead != raw.size()) {
        pfile->Seek(origPos, 0);
        Core::Logger::Error("NativeOptionsMenu: short read on '%s' (%zu/%zu).", rawPath, totalRead, raw.size());
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    std::vector<uint8_t> patched;
    std::string err;
    if (!PatchMenuOptionsGfx(raw, patched, &err)) {
        pfile->Seek(origPos, 0);
        Core::Logger::Error("NativeOptionsMenu: PatchMenuOptionsGfx failed (%s), keeping original.", err.c_str());
        return g_origBeginSwfLoading(loadProcess, pfile);
    }

    auto* memFile = new InMemoryGfxFile(std::move(patched), rawPath);
    const size_t patchedLen = static_cast<size_t>(memFile->GetLength());

    const bool ok = g_origBeginSwfLoading(loadProcess, memFile);
    ReleaseScaleformFile(memFile);

    if (ok) {
        Core::Logger::Info("NativeOptionsMenu: injected native VOLANTE & FFB category (%zu -> %zu bytes, path='%s').",
                           raw.size(), patchedLen, rawPath);
        return true;
    }

    Core::Logger::Error("NativeOptionsMenu: BeginSWFLoading rejected patched GFX, falling back to original.");
    pfile->Seek(origPos, 0);
    return g_origBeginSwfLoading(loadProcess, pfile);
}

void __fastcall HookedExternalInterfaceCall(void* self, AS3Value* result, uint32_t argc, const AS3Value* argv) {
    if (argc >= 2 && argv != nullptr) {
        std::string nsTag;
        if (TryReadAs3String(argv[0], nsTag) && nsTag == "WheelMod") {
            std::string cmd;
            if (TryReadAs3String(argv[1], cmd)) {
                if (cmd == "get" && argc >= 3) {
                    std::string key;
                    if (TryReadAs3String(argv[2], key)) {
                        HandleWheelGet(key, result);
                        return;
                    }
                } else if (cmd == "set" && argc >= 4) {
                    std::string key;
                    double val = 0.0;
                    if (TryReadAs3String(argv[2], key) && TryReadAs3Number(argv[3], val)) {
                        HandleWheelSet(key, val);
                        ClearAs3Result(result);
                        return;
                    }
                } else if (cmd == "save") {
                    Config::ConfigManager::Save();
                    ClearAs3Result(result);
                    return;
                } else if (cmd == "reset") {
                    HandleWheelReset();
                    ClearAs3Result(result);
                    return;
                } else if (cmd == "openOverlay") {
                    Dx11Overlay::SetOpen(true);
                    ClearAs3Result(result);
                    return;
                } else if (cmd == "testFfb") {
                    Input::DirectInputWheel::Instance().SetManualTestForce(0.55f, 0.15f, 700);
                    ClearAs3Result(result);
                    return;
                } else if (cmd == "reloadLut") {
                    const bool loaded = Input::DirectInputWheel::Instance().ReloadLut();
                    Core::Logger::Info("NativeOptionsMenu: reloadLut -> %s", loaded ? "loaded" : "not found");
                    ClearAs3Result(result);
                    return;
                }
            }
            ClearAs3Result(result);
            return;
        }
    }

    g_origExtCall(self, result, argc, argv);
}

} // namespace

bool NativeOptionsMenu::Initialize() {
    if (g_hooked) return true;

    g_beginSwfTarget = ScanUniqueBytes(kBeginSwfPattern, sizeof(kBeginSwfPattern));
    g_extCallTarget = ScanUniqueBytes(kExtCallPattern, sizeof(kExtCallPattern));
    if (!g_beginSwfTarget || !g_extCallTarget) {
        Core::Logger::Error("NativeOptionsMenu: Scaleform AOB scan failed (BeginSWF=%p, ExtCall=%p).",
                            g_beginSwfTarget, g_extCallTarget);
        return false;
    }

    ResolveValueReleaseHelpers(g_extCallTarget);

    if (MH_CreateHook(g_beginSwfTarget, reinterpret_cast<void*>(&HookedBeginSwfLoading),
                      reinterpret_cast<void**>(&g_origBeginSwfLoading)) != MH_OK ||
        MH_EnableHook(g_beginSwfTarget) != MH_OK) {
        Core::Logger::Error("NativeOptionsMenu: failed to hook Scaleform LoadProcess::BeginSWFLoading.");
        g_beginSwfTarget = nullptr;
        return false;
    }

    if (MH_CreateHook(g_extCallTarget, reinterpret_cast<void*>(&HookedExternalInterfaceCall),
                      reinterpret_cast<void**>(&g_origExtCall)) != MH_OK ||
        MH_EnableHook(g_extCallTarget) != MH_OK) {
        Core::Logger::Error("NativeOptionsMenu: failed to hook Scaleform ExternalInterface::call.");
        MH_DisableHook(g_beginSwfTarget);
        MH_RemoveHook(g_beginSwfTarget);
        g_beginSwfTarget = nullptr;
        g_extCallTarget = nullptr;
        return false;
    }

    g_hooked = true;
    Core::Logger::Info("NativeOptionsMenu: Scaleform hooks active (BeginSWF=%p, ExtCall=%p, RelW=%p, RelS=%p).",
                       g_beginSwfTarget, g_extCallTarget,
                       reinterpret_cast<void*>(g_valueReleaseWeak),
                       reinterpret_cast<void*>(g_valueReleaseStrong));
    return true;
}

void NativeOptionsMenu::Shutdown() {
    if (g_extCallTarget) {
        MH_DisableHook(g_extCallTarget);
        MH_RemoveHook(g_extCallTarget);
        g_extCallTarget = nullptr;
    }
    if (g_beginSwfTarget) {
        MH_DisableHook(g_beginSwfTarget);
        MH_RemoveHook(g_beginSwfTarget);
        g_beginSwfTarget = nullptr;
    }
    g_origBeginSwfLoading = nullptr;
    g_origExtCall = nullptr;
    g_valueReleaseWeak = nullptr;
    g_valueReleaseStrong = nullptr;
    g_hooked = false;
}

bool NativeOptionsMenu::IsHooked() {
    return g_hooked;
}

} // namespace MafiaWheel::UI
