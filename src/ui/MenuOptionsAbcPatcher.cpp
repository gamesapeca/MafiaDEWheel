#include "MenuOptionsAbcPatcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace MafiaWheel::UI {

namespace {

class ByteReader {
public:
    ByteReader(const uint8_t* data, size_t size) : m_data(data), m_size(size) {}

    size_t Pos() const { return m_pos; }
    size_t Size() const { return m_size; }
    bool Ok() const { return !m_error; }
    bool CanRead(size_t n) const { return !m_error && (m_size - m_pos) >= n; }

    uint8_t ReadU8() {
        if (!CanRead(1)) { m_error = true; return 0; }
        return m_data[m_pos++];
    }

    uint16_t ReadU16() {
        if (!CanRead(2)) { m_error = true; return 0; }
        const uint16_t v = static_cast<uint16_t>(m_data[m_pos]) |
                           (static_cast<uint16_t>(m_data[m_pos + 1]) << 8);
        m_pos += 2;
        return v;
    }

    int32_t ReadS24() {
        if (!CanRead(3)) { m_error = true; return 0; }
        uint32_t v = static_cast<uint32_t>(m_data[m_pos]) |
                     (static_cast<uint32_t>(m_data[m_pos + 1]) << 8) |
                     (static_cast<uint32_t>(m_data[m_pos + 2]) << 16);
        m_pos += 3;
        if (v & 0x800000u) v |= 0xFF000000u;
        return static_cast<int32_t>(v);
    }

    uint32_t ReadU30() {
        uint32_t result = 0;
        for (int shift = 0; shift < 35; shift += 7) {
            if (!CanRead(1)) { m_error = true; return 0; }
            const uint8_t b = m_data[m_pos++];
            result |= static_cast<uint32_t>(b & 0x7Fu) << shift;
            if ((b & 0x80u) == 0) {
                return result;
            }
        }
        m_error = true;
        return 0;
    }

    int32_t ReadS32() {
        return static_cast<int32_t>(ReadU30());
    }

    double ReadDouble() {
        if (!CanRead(8)) { m_error = true; return 0.0; }
        double v = 0.0;
        std::memcpy(&v, m_data + m_pos, 8);
        m_pos += 8;
        return v;
    }

    std::vector<uint8_t> ReadBytes(size_t n) {
        if (!CanRead(n)) { m_error = true; return {}; }
        std::vector<uint8_t> out(m_data + m_pos, m_data + m_pos + n);
        m_pos += n;
        return out;
    }

private:
    const uint8_t* m_data = nullptr;
    size_t m_size = 0;
    size_t m_pos = 0;
    bool m_error = false;
};

class ByteWriter {
public:
    void WriteU8(uint8_t v) { m_buf.push_back(v); }

    void WriteU16(uint16_t v) {
        m_buf.push_back(static_cast<uint8_t>(v & 0xFFu));
        m_buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    }

    void WriteS24(int32_t v) {
        const uint32_t u = static_cast<uint32_t>(v);
        m_buf.push_back(static_cast<uint8_t>(u & 0xFFu));
        m_buf.push_back(static_cast<uint8_t>((u >> 8) & 0xFFu));
        m_buf.push_back(static_cast<uint8_t>((u >> 16) & 0xFFu));
    }

    void WriteU30(uint32_t v) {
        do {
            uint8_t b = static_cast<uint8_t>(v & 0x7Fu);
            v >>= 7;
            if (v != 0) b |= 0x80u;
            m_buf.push_back(b);
        } while (v != 0);
    }

    void WriteS32(int32_t v) {
        WriteU30(static_cast<uint32_t>(v));
    }

    void WriteDouble(double v) {
        uint8_t bytes[8]{};
        std::memcpy(bytes, &v, 8);
        m_buf.insert(m_buf.end(), bytes, bytes + 8);
    }

    void WriteBytes(const uint8_t* data, size_t n) {
        m_buf.insert(m_buf.end(), data, data + n);
    }

    void WriteBytes(const std::vector<uint8_t>& v) {
        m_buf.insert(m_buf.end(), v.begin(), v.end());
    }

    void WritePushSmallInt(uint32_t v) {
        if (v < 128u) {
            WriteU8(0x24u); // pushbyte
            WriteU8(static_cast<uint8_t>(v));
        } else {
            WriteU8(0x25u); // pushshort
            WriteU30(v);
        }
    }

    std::vector<uint8_t>& Buffer() { return m_buf; }
    const std::vector<uint8_t>& Buffer() const { return m_buf; }

private:
    std::vector<uint8_t> m_buf;
};

struct NamespaceInfo {
    uint8_t kind = 0;
    uint32_t nameIdx = 0;
};

struct MultinameInfo {
    uint8_t kind = 0;
    uint32_t nsIdx = 0;
    uint32_t nameIdx = 0;
    uint32_t nsSetIdx = 0;
    uint32_t typeDefIdx = 0;
    std::vector<uint32_t> typeParams;
};

struct MethodInfo {
    std::vector<uint32_t> paramTypes;
    uint32_t returnType = 0;
    uint32_t nameIdx = 0;
    uint8_t flags = 0;
    std::vector<uint8_t> trailingRaw;
};

struct TraitInfo {
    uint32_t nameIdx = 0;
    uint8_t kindByte = 0;
    uint32_t slotOrDispId = 0;
    uint32_t typeOrMethodOrClassIdx = 0;
    uint32_t vIndex = 0;
    uint8_t vKind = 0;
    std::vector<uint32_t> metadata;
};

struct InstanceInfo {
    uint32_t nameIdx = 0;
    uint32_t superIdx = 0;
    uint8_t flags = 0;
    uint32_t protectedNs = 0;
    std::vector<uint32_t> interfaces;
    uint32_t iinit = 0;
    std::vector<TraitInfo> traits;
};

struct ExceptionInfo {
    uint32_t from = 0;
    uint32_t to = 0;
    uint32_t target = 0;
    uint32_t excType = 0;
    uint32_t varName = 0;
};

struct MethodBodyInfo {
    uint32_t methodIdx = 0;
    uint32_t maxStack = 0;
    uint32_t localCount = 0;
    uint32_t initScopeDepth = 0;
    uint32_t maxScopeDepth = 0;
    std::vector<uint8_t> code;
    std::vector<ExceptionInfo> exceptions;
    std::vector<TraitInfo> traits;
};

struct AbcFile {
    uint16_t minorVer = 0;
    uint16_t majorVer = 0;

    std::vector<int32_t> ints;
    std::vector<uint32_t> uints;
    std::vector<double> doubles;
    std::vector<std::string> strings;
    std::vector<NamespaceInfo> namespaces;
    std::vector<std::vector<uint32_t>> nsSets;
    std::vector<MultinameInfo> multinames;

    std::vector<MethodInfo> methods;
    std::vector<uint8_t> metadataRaw;
    std::vector<InstanceInfo> instances;
    std::vector<uint8_t> classesRaw;
    std::vector<uint8_t> scriptsRaw;
    std::vector<MethodBodyInfo> bodies;

    uint32_t FindOrAddInt(int32_t val) {
        for (size_t i = 1; i < ints.size(); ++i) {
            if (ints[i] == val) return static_cast<uint32_t>(i);
        }
        ints.push_back(val);
        return static_cast<uint32_t>(ints.size() - 1);
    }

    uint32_t FindOrAddDouble(double val) {
        for (size_t i = 1; i < doubles.size(); ++i) {
            if (std::memcmp(&doubles[i], &val, sizeof(double)) == 0) {
                return static_cast<uint32_t>(i);
            }
        }
        doubles.push_back(val);
        return static_cast<uint32_t>(doubles.size() - 1);
    }

    uint32_t FindOrAddString(const std::string& s) {
        for (size_t i = 1; i < strings.size(); ++i) {
            if (strings[i] == s) return static_cast<uint32_t>(i);
        }
        strings.push_back(s);
        return static_cast<uint32_t>(strings.size() - 1);
    }

    uint32_t FindPublicEmptyNs() const {
        for (size_t i = 1; i < namespaces.size(); ++i) {
            if (namespaces[i].kind == 0x16u &&
                namespaces[i].nameIdx < strings.size() &&
                strings[namespaces[i].nameIdx].empty()) {
                return static_cast<uint32_t>(i);
            }
        }
        return 0;
    }

    uint32_t FindOrAddPublicQName(const std::string& name, uint32_t publicNs) {
        const uint32_t nameIdx = FindOrAddString(name);
        for (size_t i = 1; i < multinames.size(); ++i) {
            if (multinames[i].kind == 0x07u &&
                multinames[i].nsIdx == publicNs &&
                multinames[i].nameIdx == nameIdx) {
                return static_cast<uint32_t>(i);
            }
        }
        MultinameInfo mn{};
        mn.kind = 0x07u;
        mn.nsIdx = publicNs;
        mn.nameIdx = nameIdx;
        multinames.push_back(mn);
        return static_cast<uint32_t>(multinames.size() - 1);
    }

    uint32_t FindQName(const std::string& nsName, const std::string& name) const {
        for (size_t i = 1; i < multinames.size(); ++i) {
            const auto& mn = multinames[i];
            if (mn.kind == 0x07u && mn.nsIdx < namespaces.size() && mn.nameIdx < strings.size()) {
                const uint32_t nsStrIdx = namespaces[mn.nsIdx].nameIdx;
                if (nsStrIdx < strings.size() &&
                    strings[nsStrIdx] == nsName &&
                    strings[mn.nameIdx] == name) {
                    return static_cast<uint32_t>(i);
                }
            }
        }
        return 0;
    }

    std::string MultinameBaseName(uint32_t idx) const {
        if (idx == 0 || idx >= multinames.size()) return "";
        const auto& mn = multinames[idx];
        if ((mn.kind == 0x07u || mn.kind == 0x0Du || mn.kind == 0x0Fu || mn.kind == 0x10u ||
             mn.kind == 0x09u || mn.kind == 0x0Eu) &&
            mn.nameIdx < strings.size()) {
            return strings[mn.nameIdx];
        }
        return "";
    }

    std::string MultinameNsName(uint32_t idx) const {
        if (idx == 0 || idx >= multinames.size()) return "";
        const auto& mn = multinames[idx];
        if ((mn.kind == 0x07u || mn.kind == 0x0Du) && mn.nsIdx < namespaces.size()) {
            const uint32_t nsStr = namespaces[mn.nsIdx].nameIdx;
            if (nsStr < strings.size()) return strings[nsStr];
        }
        return "";
    }

    MethodBodyInfo* FindBody(uint32_t methodIdx) {
        for (auto& b : bodies) {
            if (b.methodIdx == methodIdx) return &b;
        }
        return nullptr;
    }
};

bool ReadTraits(ByteReader& r, std::vector<TraitInfo>& outTraits) {
    const uint32_t count = r.ReadU30();
    if (!r.Ok()) return false;
    outTraits.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        TraitInfo t{};
        t.nameIdx = r.ReadU30();
        t.kindByte = r.ReadU8();
        const uint8_t kind = t.kindByte & 0x0Fu;
        if (kind == 0 || kind == 6) {
            t.slotOrDispId = r.ReadU30();
            t.typeOrMethodOrClassIdx = r.ReadU30();
            t.vIndex = r.ReadU30();
            if (t.vIndex != 0) t.vKind = r.ReadU8();
        } else if (kind == 1 || kind == 2 || kind == 3 || kind == 4 || kind == 5) {
            t.slotOrDispId = r.ReadU30();
            t.typeOrMethodOrClassIdx = r.ReadU30();
        } else {
            return false;
        }
        if (t.kindByte & 0x40u) {
            const uint32_t mCount = r.ReadU30();
            t.metadata.reserve(mCount);
            for (uint32_t m = 0; m < mCount; ++m) {
                t.metadata.push_back(r.ReadU30());
            }
        }
        if (!r.Ok()) return false;
        outTraits.push_back(std::move(t));
    }
    return true;
}

void WriteTraits(ByteWriter& w, const std::vector<TraitInfo>& traits) {
    w.WriteU30(static_cast<uint32_t>(traits.size()));
    for (const auto& t : traits) {
        w.WriteU30(t.nameIdx);
        w.WriteU8(t.kindByte);
        const uint8_t kind = t.kindByte & 0x0Fu;
        if (kind == 0 || kind == 6) {
            w.WriteU30(t.slotOrDispId);
            w.WriteU30(t.typeOrMethodOrClassIdx);
            w.WriteU30(t.vIndex);
            if (t.vIndex != 0) w.WriteU8(t.vKind);
        } else {
            w.WriteU30(t.slotOrDispId);
            w.WriteU30(t.typeOrMethodOrClassIdx);
        }
        if (t.kindByte & 0x40u) {
            w.WriteU30(static_cast<uint32_t>(t.metadata.size()));
            for (uint32_t m : t.metadata) w.WriteU30(m);
        }
    }
}

bool SkipTraits(ByteReader& r) {
    std::vector<TraitInfo> tmp;
    return ReadTraits(r, tmp);
}

bool ParseAbc(const uint8_t* data, size_t size, AbcFile& abc) {
    ByteReader r(data, size);
    abc.minorVer = r.ReadU16();
    abc.majorVer = r.ReadU16();
    if (!r.Ok() || abc.majorVer != 46) return false;

    const uint32_t intCount = r.ReadU30();
    abc.ints.push_back(0);
    for (uint32_t i = 1; i < intCount; ++i) abc.ints.push_back(r.ReadS32());

    const uint32_t uintCount = r.ReadU30();
    abc.uints.push_back(0);
    for (uint32_t i = 1; i < uintCount; ++i) abc.uints.push_back(r.ReadU30());

    const uint32_t doubleCount = r.ReadU30();
    abc.doubles.push_back(0.0);
    for (uint32_t i = 1; i < doubleCount; ++i) abc.doubles.push_back(r.ReadDouble());

    const uint32_t strCount = r.ReadU30();
    abc.strings.emplace_back();
    for (uint32_t i = 1; i < strCount; ++i) {
        const uint32_t len = r.ReadU30();
        auto bytes = r.ReadBytes(len);
        if (!r.Ok()) return false;
        abc.strings.emplace_back(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    }

    const uint32_t nsCount = r.ReadU30();
    abc.namespaces.push_back({});
    for (uint32_t i = 1; i < nsCount; ++i) {
        NamespaceInfo ns{};
        ns.kind = r.ReadU8();
        ns.nameIdx = r.ReadU30();
        abc.namespaces.push_back(ns);
    }

    const uint32_t nsSetCount = r.ReadU30();
    abc.nsSets.emplace_back();
    for (uint32_t i = 1; i < nsSetCount; ++i) {
        const uint32_t cnt = r.ReadU30();
        std::vector<uint32_t> set;
        set.reserve(cnt);
        for (uint32_t j = 0; j < cnt; ++j) set.push_back(r.ReadU30());
        abc.nsSets.push_back(std::move(set));
    }

    const uint32_t mnCount = r.ReadU30();
    abc.multinames.push_back({});
    for (uint32_t i = 1; i < mnCount; ++i) {
        MultinameInfo mn{};
        mn.kind = r.ReadU8();
        switch (mn.kind) {
            case 0x07: case 0x0D:
                mn.nsIdx = r.ReadU30();
                mn.nameIdx = r.ReadU30();
                break;
            case 0x0F: case 0x10:
                mn.nameIdx = r.ReadU30();
                break;
            case 0x11: case 0x12:
                break;
            case 0x09: case 0x0E:
                mn.nameIdx = r.ReadU30();
                mn.nsSetIdx = r.ReadU30();
                break;
            case 0x1B: case 0x1C:
                mn.nsSetIdx = r.ReadU30();
                break;
            case 0x1D: {
                mn.typeDefIdx = r.ReadU30();
                const uint32_t pc = r.ReadU30();
                mn.typeParams.reserve(pc);
                for (uint32_t p = 0; p < pc; ++p) mn.typeParams.push_back(r.ReadU30());
                break;
            }
            default:
                return false;
        }
        abc.multinames.push_back(std::move(mn));
    }
    if (!r.Ok()) return false;

    const uint32_t methodCount = r.ReadU30();
    abc.methods.reserve(methodCount + 8);
    for (uint32_t i = 0; i < methodCount; ++i) {
        MethodInfo m{};
        const uint32_t pc = r.ReadU30();
        m.returnType = r.ReadU30();
        m.paramTypes.reserve(pc);
        for (uint32_t p = 0; p < pc; ++p) m.paramTypes.push_back(r.ReadU30());
        m.nameIdx = r.ReadU30();
        m.flags = r.ReadU8();
        const size_t trailStart = r.Pos();
        if (m.flags & 0x08u) {
            const uint32_t oc = r.ReadU30();
            for (uint32_t o = 0; o < oc; ++o) {
                r.ReadU30();
                r.ReadU8();
            }
        }
        if (m.flags & 0x80u) {
            for (uint32_t p = 0; p < pc; ++p) r.ReadU30();
        }
        if (!r.Ok()) return false;
        if (r.Pos() > trailStart) {
            m.trailingRaw.assign(data + trailStart, data + r.Pos());
        }
        abc.methods.push_back(std::move(m));
    }

    const size_t metaStart = r.Pos();
    const uint32_t metaCount = r.ReadU30();
    for (uint32_t i = 0; i < metaCount; ++i) {
        r.ReadU30();
        const uint32_t ic = r.ReadU30();
        for (uint32_t j = 0; j < ic; ++j) {
            r.ReadU30();
            r.ReadU30();
        }
    }
    if (!r.Ok()) return false;
    abc.metadataRaw.assign(data + metaStart, data + r.Pos());

    const uint32_t classCount = r.ReadU30();
    abc.instances.reserve(classCount);
    for (uint32_t i = 0; i < classCount; ++i) {
        InstanceInfo inst{};
        inst.nameIdx = r.ReadU30();
        inst.superIdx = r.ReadU30();
        inst.flags = r.ReadU8();
        if (inst.flags & 0x08u) inst.protectedNs = r.ReadU30();
        const uint32_t ic = r.ReadU30();
        inst.interfaces.reserve(ic);
        for (uint32_t j = 0; j < ic; ++j) inst.interfaces.push_back(r.ReadU30());
        inst.iinit = r.ReadU30();
        if (!ReadTraits(r, inst.traits)) return false;
        abc.instances.push_back(std::move(inst));
    }

    const size_t classesStart = r.Pos();
    for (uint32_t i = 0; i < classCount; ++i) {
        r.ReadU30();
        if (!SkipTraits(r)) return false;
    }
    if (!r.Ok()) return false;
    abc.classesRaw.assign(data + classesStart, data + r.Pos());

    const size_t scriptsStart = r.Pos();
    const uint32_t scriptCount = r.ReadU30();
    for (uint32_t i = 0; i < scriptCount; ++i) {
        r.ReadU30();
        if (!SkipTraits(r)) return false;
    }
    if (!r.Ok()) return false;
    abc.scriptsRaw.assign(data + scriptsStart, data + r.Pos());

    const uint32_t bodyCount = r.ReadU30();
    abc.bodies.reserve(bodyCount + 8);
    for (uint32_t i = 0; i < bodyCount; ++i) {
        MethodBodyInfo b{};
        b.methodIdx = r.ReadU30();
        b.maxStack = r.ReadU30();
        b.localCount = r.ReadU30();
        b.initScopeDepth = r.ReadU30();
        b.maxScopeDepth = r.ReadU30();
        const uint32_t codeLen = r.ReadU30();
        b.code = r.ReadBytes(codeLen);
        const uint32_t excCount = r.ReadU30();
        b.exceptions.reserve(excCount);
        for (uint32_t e = 0; e < excCount; ++e) {
            ExceptionInfo ex{};
            ex.from = r.ReadU30();
            ex.to = r.ReadU30();
            ex.target = r.ReadU30();
            ex.excType = r.ReadU30();
            ex.varName = r.ReadU30();
            b.exceptions.push_back(ex);
        }
        if (!ReadTraits(r, b.traits) || !r.Ok()) return false;
        abc.bodies.push_back(std::move(b));
    }

    return r.Ok() && (r.Pos() == size);
}

std::vector<uint8_t> SerializeAbc(const AbcFile& abc) {
    ByteWriter w;
    w.WriteU16(abc.minorVer);
    w.WriteU16(abc.majorVer);

    w.WriteU30(abc.ints.size() <= 1 ? 0 : static_cast<uint32_t>(abc.ints.size()));
    for (size_t i = 1; i < abc.ints.size(); ++i) w.WriteS32(abc.ints[i]);

    w.WriteU30(abc.uints.size() <= 1 ? 0 : static_cast<uint32_t>(abc.uints.size()));
    for (size_t i = 1; i < abc.uints.size(); ++i) w.WriteU30(abc.uints[i]);

    w.WriteU30(abc.doubles.size() <= 1 ? 0 : static_cast<uint32_t>(abc.doubles.size()));
    for (size_t i = 1; i < abc.doubles.size(); ++i) w.WriteDouble(abc.doubles[i]);

    w.WriteU30(abc.strings.size() <= 1 ? 0 : static_cast<uint32_t>(abc.strings.size()));
    for (size_t i = 1; i < abc.strings.size(); ++i) {
        w.WriteU30(static_cast<uint32_t>(abc.strings[i].size()));
        w.WriteBytes(reinterpret_cast<const uint8_t*>(abc.strings[i].data()), abc.strings[i].size());
    }

    w.WriteU30(abc.namespaces.size() <= 1 ? 0 : static_cast<uint32_t>(abc.namespaces.size()));
    for (size_t i = 1; i < abc.namespaces.size(); ++i) {
        w.WriteU8(abc.namespaces[i].kind);
        w.WriteU30(abc.namespaces[i].nameIdx);
    }

    w.WriteU30(abc.nsSets.size() <= 1 ? 0 : static_cast<uint32_t>(abc.nsSets.size()));
    for (size_t i = 1; i < abc.nsSets.size(); ++i) {
        w.WriteU30(static_cast<uint32_t>(abc.nsSets[i].size()));
        for (uint32_t ns : abc.nsSets[i]) w.WriteU30(ns);
    }

    w.WriteU30(abc.multinames.size() <= 1 ? 0 : static_cast<uint32_t>(abc.multinames.size()));
    for (size_t i = 1; i < abc.multinames.size(); ++i) {
        const auto& mn = abc.multinames[i];
        w.WriteU8(mn.kind);
        switch (mn.kind) {
            case 0x07: case 0x0D:
                w.WriteU30(mn.nsIdx);
                w.WriteU30(mn.nameIdx);
                break;
            case 0x0F: case 0x10:
                w.WriteU30(mn.nameIdx);
                break;
            case 0x11: case 0x12:
                break;
            case 0x09: case 0x0E:
                w.WriteU30(mn.nameIdx);
                w.WriteU30(mn.nsSetIdx);
                break;
            case 0x1B: case 0x1C:
                w.WriteU30(mn.nsSetIdx);
                break;
            case 0x1D:
                w.WriteU30(mn.typeDefIdx);
                w.WriteU30(static_cast<uint32_t>(mn.typeParams.size()));
                for (uint32_t p : mn.typeParams) w.WriteU30(p);
                break;
            default:
                break;
        }
    }

    w.WriteU30(static_cast<uint32_t>(abc.methods.size()));
    for (const auto& m : abc.methods) {
        w.WriteU30(static_cast<uint32_t>(m.paramTypes.size()));
        w.WriteU30(m.returnType);
        for (uint32_t p : m.paramTypes) w.WriteU30(p);
        w.WriteU30(m.nameIdx);
        w.WriteU8(m.flags);
        w.WriteBytes(m.trailingRaw);
    }

    w.WriteBytes(abc.metadataRaw);

    w.WriteU30(static_cast<uint32_t>(abc.instances.size()));
    for (const auto& inst : abc.instances) {
        w.WriteU30(inst.nameIdx);
        w.WriteU30(inst.superIdx);
        w.WriteU8(inst.flags);
        if (inst.flags & 0x08u) w.WriteU30(inst.protectedNs);
        w.WriteU30(static_cast<uint32_t>(inst.interfaces.size()));
        for (uint32_t iface : inst.interfaces) w.WriteU30(iface);
        w.WriteU30(inst.iinit);
        WriteTraits(w, inst.traits);
    }

    w.WriteBytes(abc.classesRaw);
    w.WriteBytes(abc.scriptsRaw);

    w.WriteU30(static_cast<uint32_t>(abc.bodies.size()));
    for (const auto& b : abc.bodies) {
        w.WriteU30(b.methodIdx);
        w.WriteU30(b.maxStack);
        w.WriteU30(b.localCount);
        w.WriteU30(b.initScopeDepth);
        w.WriteU30(b.maxScopeDepth);
        w.WriteU30(static_cast<uint32_t>(b.code.size()));
        w.WriteBytes(b.code);
        w.WriteU30(static_cast<uint32_t>(b.exceptions.size()));
        for (const auto& ex : b.exceptions) {
            w.WriteU30(ex.from);
            w.WriteU30(ex.to);
            w.WriteU30(ex.target);
            w.WriteU30(ex.excType);
            w.WriteU30(ex.varName);
        }
        WriteTraits(w, b.traits);
    }

    return w.Buffer();
}

void SkipInstructionOperands(ByteReader& r, uint8_t op) {
    switch (op) {
        case 0x0C: case 0x0D: case 0x0E: case 0x0F:
        case 0x10: case 0x11: case 0x12: case 0x13:
        case 0x14: case 0x15: case 0x16: case 0x17:
        case 0x18: case 0x19: case 0x1A:
            r.ReadS24();
            break;
        case 0x1B: {
            r.ReadS24();
            const uint32_t cnt = r.ReadU30();
            for (uint32_t i = 0; i <= cnt; ++i) r.ReadS24();
            break;
        }
        case 0x24: case 0x65:
            r.ReadU8();
            break;
        case 0x08: case 0x25: case 0x2C: case 0x2D: case 0x2E: case 0x2F:
        case 0x31: case 0x40: case 0x41: case 0x42: case 0x49: case 0x53:
        case 0x55: case 0x56: case 0x58: case 0x59: case 0x5A: case 0x5D:
        case 0x5E: case 0x60: case 0x61: case 0x62: case 0x63: case 0x66:
        case 0x68: case 0x6A: case 0x6C: case 0x6D: case 0x80: case 0x86:
        case 0x92: case 0x94: case 0xB2: case 0xC2: case 0xC3: case 0xF0:
        case 0xF1:
            r.ReadU30();
            break;
        case 0x32: case 0x43: case 0x44: case 0x45: case 0x46: case 0x4A:
        case 0x4C: case 0x4E: case 0x4F:
            r.ReadU30();
            r.ReadU30();
            break;
        case 0xEF:
            r.ReadU8();
            r.ReadU30();
            r.ReadU8();
            r.ReadU30();
            break;
        default:
            break;
    }
}

void WriteS24At(std::vector<uint8_t>& code, size_t offset, int32_t val) {
    const uint32_t u = static_cast<uint32_t>(val);
    code[offset] = static_cast<uint8_t>(u & 0xFFu);
    code[offset + 1] = static_cast<uint8_t>((u >> 8) & 0xFFu);
    code[offset + 2] = static_cast<uint8_t>((u >> 16) & 0xFFu);
}

enum class WheelOptKind {
    Divider,
    Toggle,
    Choice,
    Range,
    Button
};

struct WheelOptDef {
    WheelOptKind kind = WheelOptKind::Toggle;
    const char* key = "";
    const char* label = "";
    const char* desc = "";
    std::vector<const char*> choices;
    double rangeMin = 0.0;
    double rangeMax = 1.0;
    double step = 0.05;
    double displayMult = 100.0;
};

WheelOptDef DividerItem() {
    WheelOptDef d{};
    d.kind = WheelOptKind::Divider;
    return d;
}

std::vector<WheelOptDef> BuildWheelOptionDefs() {
    return {
        // Section 1: General, Steering & Wheel Calibration
        { WheelOptKind::Toggle, "enabled", "MOD VOLANTE",
          "Chave geral para direção, pedais, câmbio H e Force Feedback no volante.\n"
          "Se desligada, todo o controle volta ao gamepad ou teclado. Ao subir em motos, o controle também retorna ao padrão do jogo.",
          {"$off", "$on"} },

        { WheelOptKind::Button, "openOverlay", "PAINEL USB: MAPEAR EIXOS / BOTÕES",
          "Abre o painel interativo (atalho Insert ou F9) para vincular volante, pedais, câmbio H e visualizar telemetria ao vivo.\n"
          "Use este painel sempre que trocar de porta USB ou precisar recalibrar o curso mínimo e máximo dos eixos.", },

        { WheelOptKind::Choice, "wheelRotationDegrees", "ROTAÇÃO DO VOLANTE (DRIVER)",
          "Deve coincidir exatamente com o ângulo configurado no software do seu volante (Logitech G HUB, Thrustmaster ou Fanatec).\n"
          "Ângulos menores (360°–540°) deixam o esterço mais rápido; maiores (900°–1080°) preservam a precisão real dos carros da época.",
          {"270°", "360°", "450°", "540°", "720°", "900°", "1080°"} },

        { WheelOptKind::Choice, "steeringLockType", "CASAMENTO DE ÂNGULO (LOCK TYPE)",
          "Define como o giro físico do volante corresponde ao esterço real de cada carro.\n"
          "Em 1:1 Exato, a proporção é fiel (exigindo mais braço em carros antigos); Rápido se Nec. mantém 1:1 no centro e acelera próximo aos batentes.",
          {"DESLIGADO", "1:1 EXATO", "RÁPIDO SE NEC.", "AUTO 1:1"} },

        { WheelOptKind::Toggle, "overrideAutoCountersteer", "DIREÇÃO DIRETA 1:1 (SEM ASSISTÊNCIA)",
          "Remove a suavização artificial e o contra-esterço automático pensados para controle/teclado.\n"
          "Ligado entrega resposta pura de volante; desligado ajuda a segurar derrapagens, mas mascara a leitura da frente.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "axis_steer_invert", "VOLANTE: INVERTER EIXO",
          "Inverte a leitura do eixo de direção caso o carro vire para o lado oposto no painel de telemetria.\n"
          "Atenção: não confunda com \"Inverter Force Feedback\" — aqui você corrige apenas o sinal do sensor de giro.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "axis_steer_insideDz", "VOLANTE: ZONA MORTA CENTRAL (%)",
          "Ignora pequenos desvios ao redor do centro antes de começar a esterçar as rodas.\n"
          "Valores entre 0% e 2% mantêm a reta firme; valores altos simulam folga de caixa de direção antiga, mas reduzem a precisão em alta velocidade.",
          {}, 0.00, 0.25, 0.01, 100.0 },

        { WheelOptKind::Range, "axis_steer_outsideDz", "VOLANTE: ZONA MORTA EXTERNA (%)",
          "Antecipa o fim do curso para atingir o esterço máximo antes de encostar no batente físico do volante.\n"
          "Útil se o eixo não chega a 100% na leitura do software, porém reduz a resolução útil perto das extremidades.",
          {}, 0.00, 0.30, 0.01, 100.0 },

        { WheelOptKind::Range, "axis_steer_linearity", "VOLANTE: LINEARIDADE / GAMMA (%)",
          "Ajusta a curva de sensibilidade da direção (100 = resposta linear 1:1).\n"
          "Acima de 100 amacia o centro e acelera nas bordas; abaixo de 100 deixa o centro mais arisco. Para realismo em 900°, mantenha em 100.",
          {}, 0.25, 3.00, 0.05, 100.0 },

        DividerItem(),

        // Section 2: Transmission, H-Shifter & Clutch
        { WheelOptKind::Toggle, "useHShifter", "CÂMBIO H MANUAL",
          "Ativa câmbio em H, ponto morto real, ré e sincronização mecânica das marchas com controle direto do motor.\n"
          "Aumenta a imersão, mas exige respeitar a caixa de cada veículo (modelos dos anos 30 têm apenas 3 marchas e arranham sem embreagem).",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "useClutch", "EMBREAGEM REALISTA (MORTE E FRICÇÃO)",
          "Exige o pedal de embreagem para arrancar e trocar marchas, simulando ponto de fricção e morte do motor em baixa rotação.\n"
          "Atenção: se o motor morrer, pise na embreagem ou volte ao neutro (N) e acione a partida pelo botão de ignição ou acelerador.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "autoHeelToe", "AUTO PUNTA-TACO (AUTO-BLIP)",
          "Aplica um toque automático de acelerador ao reduzir marchas com o freio acionado, igualando o giro do motor.\n"
          "Evita o travamento brusco do eixo motriz para quem não executa punta-taco manual nos pedais.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "axis_handbrake_invert", "FREIO DE MÃO (EIXO): INVERTER",
          "Inverte a leitura do freio de mão analógico caso o carro fique travado com a alavanca solta.\n"
          "Só tem efeito quando há um eixo analógico mapeado para o freio de mão no painel USB.",
          {"$off", "$on"} },

        DividerItem(),

        // Section 3: Pedals & Response Curves
        { WheelOptKind::Range, "throttleMapGain", "ACELERADOR: MAPA PROGRESSIVO (%)",
          "Suaviza o início do curso do acelerador com abertura progressiva (0 = resposta imediata 1:1).\n"
          "Valores entre 30% e 60% facilitam dosar a saída em piso molhado ou calçamento, enquanto valores muito altos deixam a arrancada lenta.",
          {}, 0.00, 1.00, 0.05, 100.0 },

        { WheelOptKind::Toggle, "axis_throttle_invert", "ACELERADOR: INVERTER EIXO",
          "Inverte o sinal do acelerador. Necessário em diversos conjuntos (como Logitech G29/G923) cujos sensores leem valor máximo quando soltos.\n"
          "Se o carro acelerar sozinho com o pé fora do pedal, ative esta opção.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "axis_throttle_insideDz", "ACELERADOR: ZONA MORTA INICIAL (%)",
          "Descarta o primeiro contato ou ruído de potenciômetro antes de começar a acelerar.\n"
          "De 2% a 5% evita oscilação com o pé fora do pedal; zonas muito largas reduzem a precisão no início da aceleração.",
          {}, 0.00, 0.25, 0.01, 100.0 },

        { WheelOptKind::Range, "axis_throttle_linearity", "ACELERADOR: CURVA GAMMA (%)",
          "Altera a curva de progressão do acelerador (100 = linear).\n"
          "Acima de 100 oferece controle mais fino em baixa rotação; abaixo de 100 antecipa a entrega de torque logo no toque inicial.",
          {}, 0.25, 3.00, 0.05, 100.0 },

        { WheelOptKind::Range, "brakeInputSplit", "FREIO 2 ESTÁGIOS: PONTO DIVISÃO (%)",
          "Define em qual porcentagem do pedal começa o segundo estágio de força (100 = desativado, resposta em estágio único).\n"
          "Ajustado entre 65% e 75% com ganho final elevado, melhora a modulação antes do bloqueio das rodas.",
          {}, 0.30, 1.00, 0.05, 100.0 },

        { WheelOptKind::Range, "brakeSplitCoef", "FREIO 2 ESTÁGIOS: GANHO FINAL (%)",
          "Multiplicador de pressão aplicado após o ponto de divisão do freio (100 = neutro).\n"
          "Valores acima de 120 compensam batentes de borracha duros no fim do curso; valores baixos evitam travamento repentino.",
          {}, 0.70, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "brakeDelayMs", "FREIO: ATRASO HIDRÁULICO (MS)",
          "Simula a demora de resposta hidráulica e dos freios a tambor dos carros antigos (escalado por veículo).\n"
          "Entre 15 ms e 35 ms evita bloqueio imediato em toques curtos; acima de 50 ms gera atraso perceptível na frenagem.",
          {}, 0.0, 80.0, 5.0, 1.0 },

        { WheelOptKind::Toggle, "axis_brake_invert", "FREIO: INVERTER EIXO",
          "Inverte o sinal do pedal de freio caso ele fique acionado em 100% quando em repouso.\n"
          "Confira na barra ao vivo do painel USB se a leitura só sobe ao pisar.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "axis_brake_insideDz", "FREIO: ZONA MORTA INICIAL (%)",
          "Ignora pressão leve involuntária de descanso do pé sobre o pedal de freio.\n"
          "Impede arrasto acidental em retas e lanternas acesas sem pisar, mas atrasa o primeiro toque da frenagem.",
          {}, 0.00, 0.25, 0.01, 100.0 },

        { WheelOptKind::Range, "axis_brake_linearity", "FREIO: CURVA GAMMA (%)",
          "Define a curva de força do pedal de freio (100 = linear).\n"
          "Abaixo de 100 aumenta a mordida inicial com menos força; acima de 100 amplia a faixa de modulação para pedais leves.",
          {}, 0.25, 3.00, 0.05, 100.0 },

        { WheelOptKind::Toggle, "axis_clutch_invert", "EMBREAGEM: INVERTER EIXO",
          "Inverte a leitura do pedal de embreagem caso ela fique desacoplada com o pé fora do pedal.\n"
          "Se o motor subir giro em marcha engatada sem mover o carro, experimente inverter esta opção.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "axis_clutch_insideDz", "EMBREAGEM: ZONA MORTA INICIAL (%)",
          "Cria uma folga livre no topo do pedal antes de iniciar o desacoplamento da embreagem.\n"
          "Evita patinação por apoio leve do pé; valores altos demais encurtam o curso útil do ponto de fricção.",
          {}, 0.00, 0.25, 0.01, 100.0 },

        DividerItem(),

        // Section 4: Force Feedback - Core Forces & Vehicle Physics
        { WheelOptKind::Toggle, "ffbEnabled", "FORCE FEEDBACK (FFB)",
          "Ativa a geração física de forças no volante via DirectInput.\n"
          "Desligar remove todo torque e resistência do motor, útil apenas para testes ou pilotagem sem retorno físico.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "invertFfb", "INVERTER FORCE FEEDBACK",
          "Inverte o sentido das forças aplicadas ao motor do volante.\n"
          "Aviso: se ao soltar o volante na curva ele puxar para o batente em vez de alinhar para o centro, altere esta opção imediatamente.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "masterGain", "FORÇA GERAL DO FFB / MASTER (%)",
          "Multiplicador principal de intensidade do FFB, protegido por compressão progressiva contra cortes.\n"
          "Valores altos aumentam o peso em volantes de engrenagem, mas acima de 160% comprimem detalhes finos e aquecem o motor.",
          {}, 0.10, 2.50, 0.05, 100.0 },

        { WheelOptKind::Toggle, "useVehiclePhysicsProfile", "PERFIS DE FÍSICA POR CARRO (51)",
          "Aplica massa, ângulo de caster, rigidez de pneu e molas reais conforme o modelo dirigido.\n"
          "Ligado diferencia um Bolt Ace leve e direto de um sedã V12 pesado; desligado aplica uma base uniforme para todos.",
          {"$off", "$on"} },

        { WheelOptKind::Range, "mechanicalGain", "TRILHA MECÂNICA / CASTER (%)",
          "Força de autoalinhamento gerada pela geometria da suspensão dianteira e pelo ângulo de caster.\n"
          "É a base do retorno de curva e contra-esterço; baixa deixa a direção solta, excessiva endurece demais em alta velocidade.",
          {}, 0.00, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "pneumaticGain", "TRILHA PNEUMÁTICA / ADERÊNCIA (%)",
          "Torque gerado pela deformação dos pneus dianteiros: alivia o volante quando a frente perde aderência ou trava.\n"
          "Fundamental para sentir subesterço no limite; acima de 130% pode pesar o início da entrada de curva.",
          {}, 0.00, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "loadSensitivity", "SENSIBILIDADE À CARGA DIANTEIRA (%)",
          "Aumenta o peso da direção sob frenagem e apoio em curva, e alivia o volante em lombadas ou saltos.\n"
          "Realça transferências de peso, embora valores elevados amplifiquem oscilações em pisos muito irregulares.",
          {}, 0.00, 1.50, 0.05, 100.0 },

        { WheelOptKind::Range, "gforceCoef", "FORÇA G LATERAL EM CURVAS (%)",
          "Adiciona um empuxo proporcional à aceleração lateral do chassi para reforçar a noção de velocidade em curvas.\n"
          "Ajuda a perceber o limite quando o pneu já está saturado; acima de 35% pode competir com o autoalinhamento natural.",
          {}, 0.00, 1.00, 0.05, 100.0 },

        { WheelOptKind::Range, "massFfbScale", "ESCALA DE MASSA / PESO REAL (%)",
          "Controla o quanto a massa do veículo altera o peso percebido no volante (100 = escala natural por modelo).\n"
          "Valores altos deixam caminhões e limusines mais pesados nos braços, podendo exigir redução no ganho Master.",
          {}, 0.50, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "casterScale", "ESCALA DE GEOMETRIA / CASTER (%)",
          "Multiplicador sobre o caster geométrico de cada carro.\n"
          "Elevar acelera o retorno para o centro e a puxada no contra-esterço; em excesso, pode gerar balanço do volante em linha reta.",
          {}, 0.50, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "tyreStiffnessScale", "ESCALA DE RIGIDEZ DOS PNEUS (%)",
          "Ajusta a firmeza da resposta inicial dos pneus ao começar a virar.\n"
          "Alto transmite sensação de pneu fino e seco no centro; baixo deixa a transição para dentro da curva mais macia.",
          {}, 0.50, 2.00, 0.05, 100.0 },

        DividerItem(),

        // Section 5: Force Feedback - Damper, Suspension, Terrain & Limits
        { WheelOptKind::Range, "damperGain", "AMORTECEDOR & ATRITO PARADO (%)",
          "Resistência mecânica da coluna e atrito dos pneus com o carro parado ou em manobras lentas.\n"
          "Segura chicotes e vibrações parasitas em reta; em excesso, abafa texturas finas e endurece balizas.",
          {}, 0.00, 1.00, 0.05, 100.0 },

        { WheelOptKind::Range, "surfaceGain", "TEXTURA DA PISTA & VIBRAÇÃO (%)",
          "Vibração de asfalto, paralelepípedos, terra e derrapagem dos pneus transmitida ao aro.\n"
          "Enriquece a leitura do piso, mas acima de 70% pode causar ruído mecânico nas engrenagens de volantes Logitech em calçamentos.",
          {}, 0.00, 1.50, 0.05, 100.0 },

        { WheelOptKind::Range, "suspensionBumpScale", "SOLAVANCOS DE SUSPENSÃO / BUMP (%)",
          "Força dos golpes assimétricos de suspensão ao cruzar trilhos de bonde, desníveis e buracos.\n"
          "Transmite cada irregularidade das rodas dianteiras; muito alto exige mais firmeza nas mãos em estradas precárias.",
          {}, 0.00, 2.50, 0.05, 100.0 },

        { WheelOptKind::Range, "collisionGain", "IMPACTOS, MEIO-FIOS & COLISÕES (%)",
          "Trancos no volante em meio-fios, aterrissagens de saltos e colisões contra obstáculos.\n"
          "Aviso: em volantes Direct Drive de alto torque, mantenha entre 60% e 90% para evitar golpes bruscos.",
          {}, 0.00, 1.50, 0.05, 100.0 },

        { WheelOptKind::Range, "softGroundDragGain", "ARRASTO EM TERRA / LAMA / GRAMA (%)",
          "Resistência lateral e peso extra ao esterçar as rodas fora do asfalto (terra batida, lama e grama).\n"
          "Reforça a sensação de atolamento fora da estrada; em 0% a direção mantém peso igual ao do asfalto.",
          {}, 0.00, 2.00, 0.05, 100.0 },

        { WheelOptKind::Range, "starterDamageGain", "MOTOR / PARTIDA / ARRANHADA (%)",
          "Pulsos no volante durante a partida elétrica, engasgos de marcha pesada e arranhadas no câmbio.\n"
          "Oferece retorno imediato de erro de marcha; reduza ou zere se preferir sentir apenas pneus e pista no volante.",
          {}, 0.00, 2.50, 0.05, 100.0 },

        { WheelOptKind::Range, "ffbSmoothing", "SUAVIZAÇÃO DO FFB (SMOOTHING)",
          "Filtro exponencial anti-ruído aplicado sobre a força principal (padrão recomendado: 150).\n"
          "Valores baixos (50–100) são mais diretos e rápidos, porém mais ásperos; altos (180–300) filtram asperezas, mas suavizam picos.",
          {}, 20.0, 450.0, 10.0, 1.0 },

        { WheelOptKind::Range, "softlockGain", "BATENTE SUAVE / SOFTLOCK (%)",
          "Barreira elástica amortecida ao alcançar o ângulo máximo de esterço de cada veículo.\n"
          "Evita giro em falso além do limite do carro; reduza caso perceba repique no fim de curso.",
          {}, 0.00, 1.00, 0.05, 100.0 },

        { WheelOptKind::Range, "minForce", "FORÇA MÍNIMA / ZONA MORTA FFB (%)",
          "Eleva forças fracas acima da zona morta mecânica do volante (ideal entre 4% e 8% em G29/G923).\n"
          "Preenche o vazio central sem perder controle; acima de 10% pode provocar oscilação rápida de um lado ao outro em reta.",
          {}, 0.00, 0.25, 0.01, 100.0 },

        DividerItem(),

        // Section 6: USB Hardware, LUT Linearization & Diagnostics
        { WheelOptKind::Toggle, "pureConstantForceFfb", "FFB PURO CONSTANTFORCE",
          "Envia todo o amortecimento dentro do canal ConstantForce e zera o efeito Damper de hardware do DirectInput.\n"
          "Útil se o driver engasgar com múltiplos efeitos simultâneos; desligado usa o damper nativo do volante parado.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "adaptiveUsbRate", "TAXA USB ADAPTATIVA (30–400 HZ)",
          "Mede a latência real da porta USB e do driver para ajustar automaticamente a cadência de envio do FFB.\n"
          "Previne engasgos por acúmulo de pacotes no driver; desligado trava o envio em 250 Hz fixos.",
          {"$off", "$on"} },

        { WheelOptKind::Toggle, "useLutCurve", "USAR CURVA LUT EXTERNA (WHEEL.LUT)",
          "Aplica uma tabela de linearização (%LOCALAPPDATA%\\MafiaDEWheel\\wheel.lut) no lugar da Força Mínima simples.\n"
          "Se o arquivo não existir ou não estiver carregado, o mod utiliza normalmente o ajuste de Força Mínima.",
          {"$off", "$on"} },

        { WheelOptKind::Button, "reloadLut", "RECARREGAR ARQUIVO WHEEL.LUT",
          "Relê do disco o arquivo %LOCALAPPDATA%\\MafiaDEWheel\\wheel.lut sem precisar reiniciar o jogo.\n"
          "Certifique-se de ativar a opção \"Usar Curva LUT Externa\" logo acima para que a tabela entre em vigor." },

        { WheelOptKind::Button, "testFfb", "TESTAR FORCE FEEDBACK (PULSO)",
          "Envia um pulso de teste ao volante por 0,7 s para confirmar comunicação DirectInput e sentido correto da força." },

        { WheelOptKind::Toggle, "recordTelemetry", "GRAVAR TELEMETRIA FFB (CSV)",
          "Registra velocidade, cargas, esterço, FFB bruto e saída final em arquivo CSV dentro de %LOCALAPPDATA%\\MafiaDEWheel.\n"
          "Esta opção volta para desligada ao fechar o jogo; utilize apenas durante sessões de ajuste fino.",
          {"$off", "$on"} },
    };
}

bool PatchAbcBinary(const uint8_t* abcIn, size_t abcSize, std::vector<uint8_t>& abcOut, std::string* outError) {
    AbcFile abc;
    if (!ParseAbc(abcIn, abcSize, abc)) {
        if (outError) *outError = "Failed to parse DoABC structure.";
        return false;
    }

    const uint32_t publicNs = abc.FindPublicEmptyNs();
    if (publicNs == 0) {
        if (outError) *outError = "Public empty namespace not found.";
        return false;
    }

    InstanceInfo* instEntries = nullptr;
    InstanceInfo* instOptions = nullptr;
    InstanceInfo* instDetails = nullptr;
    for (auto& inst : abc.instances) {
        const std::string ns = abc.MultinameNsName(inst.nameIdx);
        const std::string nm = abc.MultinameBaseName(inst.nameIdx);
        if (ns == "menu_options_fla" && nm.rfind("entries_mc", 0) == 0) {
            instEntries = &inst;
        } else if (ns == "pages" && nm == "menu_options") {
            instOptions = &inst;
        } else if (ns == "subpages" && nm == "menu_subpage_options_details") {
            instDetails = &inst;
        }
    }
    if (!instEntries || !instOptions || !instDetails) {
        if (outError) *outError = "Required menu_options AS3 classes not found.";
        return false;
    }

    auto findMethodOn = [&](const InstanceInfo* inst, const std::string& name, bool prefixMatch = false) -> uint32_t {
        for (const auto& t : inst->traits) {
            const uint8_t kind = t.kindByte & 0x0Fu;
            if (kind == 1 || kind == 2 || kind == 3) {
                const std::string bn = abc.MultinameBaseName(t.nameIdx);
                if ((!prefixMatch && bn == name) || (prefixMatch && bn.rfind(name, 0) == 0)) {
                    return t.typeOrMethodOrClassIdx;
                }
            }
        }
        return UINT32_MAX;
    };

    const uint32_t mEntry4Props = findMethodOn(instEntries, "__setProp_entry_4_mc_", true);
    const uint32_t mSetupOptions = findMethodOn(instOptions, "SetupOptionsMenu");
    const uint32_t mOpenCategory = findMethodOn(instOptions, "OpenCategoryMenu");
    const uint32_t mBuildData = findMethodOn(instDetails, "BuildData");

    if (mEntry4Props == UINT32_MAX || mSetupOptions == UINT32_MAX ||
        mOpenCategory == UINT32_MAX || mBuildData == UINT32_MAX) {
        if (outError) *outError = "Required menu_options AS3 methods not found.";
        return false;
    }

    // 1. Unhide entry_4_mc in entries_mc_6::__setProp_entry_4_mc_*
    MethodBodyInfo* bEntry4 = abc.FindBody(mEntry4Props);
    if (!bEntry4) {
        if (outError) *outError = "Method body for entry_4_mc properties not found.";
        return false;
    }
    {
        bool flipped = false;
        ByteReader cr(bEntry4->code.data(), bEntry4->code.size());
        size_t prevPushFalseOff = SIZE_MAX;
        while (cr.Pos() < cr.Size() && cr.Ok()) {
            const size_t off = cr.Pos();
            const uint8_t op = cr.ReadU8();
            if (op == 0x27u) {
                prevPushFalseOff = off;
            } else if (op == 0x61u) {
                const uint32_t mn = cr.ReadU30();
                if (prevPushFalseOff != SIZE_MAX && abc.MultinameBaseName(mn) == "visible") {
                    bEntry4->code[prevPushFalseOff] = 0x26u; // pushtrue
                    flipped = true;
                    break;
                }
                prevPushFalseOff = SIZE_MAX;
            } else {
                prevPushFalseOff = SIZE_MAX;
                SkipInstructionOperands(cr, op);
            }
        }
        if (!flipped) {
            if (outError) *outError = "Could not locate entry_4_mc.visible = false instruction.";
            return false;
        }
    }

    // 2. Increase pages:menu_options::TOTAL_ENTRIES default from 4 to 5
    {
        bool updated = false;
        for (auto& t : instOptions->traits) {
            const uint8_t kind = t.kindByte & 0x0Fu;
            if ((kind == 0 || kind == 6) && abc.MultinameBaseName(t.nameIdx) == "TOTAL_ENTRIES") {
                t.vIndex = abc.FindOrAddInt(5);
                t.vKind = 0x03u; // CONSTANT_Int
                updated = true;
                break;
            }
        }
        if (!updated) {
            if (outError) *outError = "TOTAL_ENTRIES slot trait not found.";
            return false;
        }
    }

    // 3. Add 5th category entry in pages:menu_options::SetupOptionsMenu
    const uint32_t mnInitDataEntry = abc.FindQName("", "InitDataEntry");
    const uint32_t strCatTitle = abc.FindOrAddString("VOLANTE & FFB");
    const uint32_t strCatDesc = abc.FindOrAddString(
        "Ajustes de direção, pedais, câmbio manual e Force Feedback");
    const uint32_t strUi = abc.FindOrAddString("ui");
    if (mnInitDataEntry == 0) {
        if (outError) *outError = "InitDataEntry multiname not found.";
        return false;
    }
    MethodBodyInfo* bSetup = abc.FindBody(mSetupOptions);
    if (!bSetup || bSetup->code.empty() || bSetup->code.back() != 0x47u) {
        if (outError) *outError = "Unexpected SetupOptionsMenu bytecode tail.";
        return false;
    }
    {
        bSetup->code.pop_back();
        ByteWriter cw;
        cw.WriteU8(0xD0u);
        cw.WriteU8(0x24u); cw.WriteU8(4u);
        cw.WriteU8(0x2Cu); cw.WriteU30(strCatTitle);
        cw.WriteU8(0x2Cu); cw.WriteU30(strCatDesc);
        cw.WriteU8(0x2Cu); cw.WriteU30(strUi);
        cw.WriteU8(0x4Fu); cw.WriteU30(mnInitDataEntry); cw.WriteU30(4u);
        cw.WriteU8(0x47u);
        bSetup->code.insert(bSetup->code.end(), cw.Buffer().begin(), cw.Buffer().end());
        bSetup->maxStack = std::max(bSetup->maxStack, 5u);
    }

    // 4. Patch pages:menu_options::OpenCategoryMenu case 4 -> set slot 1 = "WHEEL"
    const uint32_t strCatToken = abc.FindOrAddString("WHEEL");
    MethodBodyInfo* bOpenCat = abc.FindBody(mOpenCategory);
    if (!bOpenCat) {
        if (outError) *outError = "OpenCategoryMenu body not found.";
        return false;
    }
    {
        ByteReader cr(bOpenCat->code.data(), bOpenCat->code.size());
        size_t switchOff = SIZE_MAX;
        size_t case4FieldOff = SIZE_MAX;
        size_t afterSwitchOff = SIZE_MAX;
        while (cr.Pos() < cr.Size() && cr.Ok()) {
            const size_t off = cr.Pos();
            const uint8_t op = cr.ReadU8();
            if (op == 0x1Bu) {
                switchOff = off;
                cr.ReadS24();
                const uint32_t cnt = cr.ReadU30();
                if (cnt >= 4) {
                    for (uint32_t i = 0; i <= cnt; ++i) {
                        const size_t fldOff = cr.Pos();
                        cr.ReadS24();
                        if (i == 4) case4FieldOff = fldOff;
                    }
                    afterSwitchOff = cr.Pos();
                    break;
                }
            } else {
                SkipInstructionOperands(cr, op);
            }
        }
        if (switchOff == SIZE_MAX || case4FieldOff == SIZE_MAX || afterSwitchOff == SIZE_MAX) {
            if (outError) *outError = "lookupswitch not found in OpenCategoryMenu.";
            return false;
        }
        const size_t stubOff = bOpenCat->code.size();
        ByteWriter stub;
        stub.WriteU8(0x09u);
        stub.WriteU8(0x65u); stub.WriteU8(1u);
        stub.WriteU8(0x2Cu); stub.WriteU30(strCatToken);
        stub.WriteU8(0x6Du); stub.WriteU30(1u);
        stub.WriteU8(0x10u);
        const size_t jumpNextOff = stubOff + stub.Buffer().size() + 3;
        stub.WriteS24(static_cast<int32_t>(afterSwitchOff) - static_cast<int32_t>(jumpNextOff));

        bOpenCat->code.insert(bOpenCat->code.end(), stub.Buffer().begin(), stub.Buffer().end());
        WriteS24At(bOpenCat->code, case4FieldOff,
                   static_cast<int32_t>(stubOff) - static_cast<int32_t>(switchOff));
    }

    // 5. Resolve multinames needed for BuildData case "ui" and WheelMod closures
    const uint32_t mnExtIf = abc.FindQName("flash.external", "ExternalInterface");
    const uint32_t mnCall = abc.FindQName("", "call");
    const uint32_t mnButtonData = abc.FindQName("components", "ButtonData");
    const uint32_t mnButtonTypes = abc.FindQName("", "ButtonTypes");
    const uint32_t mnSaveFn = abc.FindQName("", "SaveFunction");
    const uint32_t mnResetFn = abc.FindQName("", "ResetFunction");
    const uint32_t mnScrollbar = abc.FindQName("", "scrollbar_mc");
    const uint32_t mnVisible = abc.FindQName("", "visible");
    const uint32_t mnTypeInt = abc.FindQName("", "TYPE_INT");
    const uint32_t mnTypeNonPct = abc.FindQName("", "TYPE_NONPERCENT");
    const uint32_t mnTypeButton = abc.FindQName("", "TYPE_BUTTON");
    if (!mnExtIf || !mnCall || !mnButtonData || !mnButtonTypes || !mnSaveFn ||
        !mnResetFn || !mnScrollbar || !mnVisible || !mnTypeInt || !mnTypeNonPct || !mnTypeButton) {
        if (outError) *outError = "Missing core AS3 multinames for BuildData patch.";
        return false;
    }

    const uint32_t mnWKey = abc.FindOrAddPublicQName("wkey", publicNs);
    const uint32_t mnWAct = abc.FindOrAddPublicQName("wact", publicNs);

    MethodBodyInfo* bBuildData = abc.FindBody(mBuildData);
    if (!bBuildData) {
        if (outError) *outError = "BuildData method body not found.";
        return false;
    }

    uint32_t mnVecFind = 0;
    uint32_t mnVecGet = 0;
    uint32_t mnVecIndexSet = 0;
    size_t bdSwitchOff = SIZE_MAX;
    size_t bdCase4FieldOff = SIZE_MAX;
    {
        ByteReader cr(bBuildData->code.data(), bBuildData->code.size());
        uint32_t lastFindProp = 0;
        uint32_t lastGetProp = 0;
        bool sawConstructButtonData = false;
        while (cr.Pos() < cr.Size() && cr.Ok()) {
            const size_t off = cr.Pos();
            const uint8_t op = cr.ReadU8();
            if (op == 0x5Du) {
                lastFindProp = cr.ReadU30();
                sawConstructButtonData = false;
            } else if (op == 0x66u) {
                lastGetProp = cr.ReadU30();
                sawConstructButtonData = false;
            } else if (op == 0x60u) {
                const uint32_t mn = cr.ReadU30();
                if (mn == mnButtonData && mnVecFind == 0 &&
                    abc.MultinameBaseName(lastFindProp) == "Vector" &&
                    abc.MultinameBaseName(lastGetProp) == "Vector") {
                    mnVecFind = lastFindProp;
                    mnVecGet = lastGetProp;
                }
                sawConstructButtonData = false;
            } else if (op == 0x4Au) {
                const uint32_t mn = cr.ReadU30();
                cr.ReadU30();
                sawConstructButtonData = (mn == mnButtonData);
            } else if (op == 0x61u) {
                const uint32_t mn = cr.ReadU30();
                if (sawConstructButtonData && mnVecIndexSet == 0) {
                    mnVecIndexSet = mn;
                }
                sawConstructButtonData = false;
            } else if (op == 0x1Bu) {
                const size_t swStart = off;
                cr.ReadS24();
                const uint32_t cnt = cr.ReadU30();
                size_t c4Off = SIZE_MAX;
                for (uint32_t i = 0; i <= cnt; ++i) {
                    const size_t fld = cr.Pos();
                    cr.ReadS24();
                    if (i == 4) c4Off = fld;
                }
                if (cnt >= 4) {
                    bdSwitchOff = swStart;
                    bdCase4FieldOff = c4Off;
                }
                sawConstructButtonData = false;
            } else {
                sawConstructButtonData = false;
                SkipInstructionOperands(cr, op);
            }
        }
    }
    if (!mnVecFind || !mnVecGet || !mnVecIndexSet || bdSwitchOff == SIZE_MAX || bdCase4FieldOff == SIZE_MAX) {
        if (outError) *outError = "Failed to locate Vector multinames or activeSection lookupswitch in BuildData.";
        return false;
    }

    // 6. Append 4 WheelMod closure methods + bodies
    const uint32_t strWheelMod = abc.FindOrAddString("WheelMod");
    const uint32_t strGet = abc.FindOrAddString("get");
    const uint32_t strSet = abc.FindOrAddString("set");
    const uint32_t strSave = abc.FindOrAddString("save");
    const uint32_t strReset = abc.FindOrAddString("reset");
    const uint32_t closureScopeDepth = bBuildData->initScopeDepth;

    auto addClosure = [&](uint32_t paramCount, uint32_t maxStack, uint32_t localCount,
                          const std::vector<uint8_t>& code) -> uint32_t {
        const uint32_t idx = static_cast<uint32_t>(abc.methods.size());
        MethodInfo mi{};
        mi.paramTypes.assign(paramCount, 0u);
        mi.returnType = 0u;
        mi.nameIdx = 0u;
        mi.flags = 0u;
        abc.methods.push_back(std::move(mi));

        MethodBodyInfo mb{};
        mb.methodIdx = idx;
        mb.maxStack = maxStack;
        mb.localCount = localCount;
        mb.initScopeDepth = closureScopeDepth;
        mb.maxScopeDepth = closureScopeDepth;
        mb.code = code;
        abc.bodies.push_back(std::move(mb));
        return idx;
    };

    uint32_t mWheelSetter = 0;
    {
        ByteWriter cw;
        cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
        cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
        cw.WriteU8(0x2Cu); cw.WriteU30(strSet);
        cw.WriteU8(0xD0u);
        cw.WriteU8(0x66u); cw.WriteU30(mnWKey);
        cw.WriteU8(0xD1u);
        cw.WriteU8(0x4Fu); cw.WriteU30(mnCall); cw.WriteU30(4u);
        cw.WriteU8(0x47u);
        mWheelSetter = addClosure(1u, 6u, 2u, cw.Buffer());
    }

    uint32_t mWheelAction = 0;
    {
        ByteWriter cw;
        cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
        cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
        cw.WriteU8(0xD0u);
        cw.WriteU8(0x66u); cw.WriteU30(mnWAct);
        cw.WriteU8(0x4Fu); cw.WriteU30(mnCall); cw.WriteU30(2u);
        cw.WriteU8(0x47u);
        mWheelAction = addClosure(0u, 4u, 1u, cw.Buffer());
    }

    uint32_t mWheelSave = 0;
    {
        ByteWriter cw;
        cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
        cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
        cw.WriteU8(0x2Cu); cw.WriteU30(strSave);
        cw.WriteU8(0x4Fu); cw.WriteU30(mnCall); cw.WriteU30(2u);
        cw.WriteU8(0x47u);
        mWheelSave = addClosure(0u, 4u, 1u, cw.Buffer());
    }

    uint32_t mWheelReset = 0;
    {
        ByteWriter cw;
        cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
        cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
        cw.WriteU8(0x2Cu); cw.WriteU30(strReset);
        cw.WriteU8(0x4Fu); cw.WriteU30(mnCall); cw.WriteU30(2u);
        cw.WriteU8(0x47u);
        mWheelReset = addClosure(0u, 4u, 1u, cw.Buffer());
    }

    bBuildData = abc.FindBody(mBuildData);
    if (!bBuildData) {
        if (outError) *outError = "BuildData body lost after closure insertion.";
        return false;
    }

    // 7. Append case "ui" implementation to BuildData and redirect lookupswitch case 4
    const uint32_t strEmpty = abc.FindOrAddString("");
    const uint32_t strIsDivider = abc.FindOrAddString("isDivider");
    const uint32_t strType = abc.FindOrAddString("type");
    const uint32_t strInitial = abc.FindOrAddString("initial");
    const uint32_t strSettings = abc.FindOrAddString("settings");
    const uint32_t strDesc = abc.FindOrAddString("desc");
    const uint32_t strSetter = abc.FindOrAddString("setter");
    const uint32_t strButtonAction = abc.FindOrAddString("buttonAction");
    const uint32_t strRange = abc.FindOrAddString("range");
    const uint32_t strMulInc = abc.FindOrAddString("multiplyIncrement");
    const uint32_t strMulDisp = abc.FindOrAddString("multiplyDisplay");
    const uint32_t strWKey = abc.FindOrAddString("wkey");
    const uint32_t strWAct = abc.FindOrAddString("wact");

    const auto opts = BuildWheelOptionDefs();
    const size_t newCaseOff = bBuildData->code.size();

    ByteWriter cw;
    cw.WriteU8(0x09u); // label

    // this.scrollbar_mc.visible = true;
    cw.WriteU8(0xD0u);
    cw.WriteU8(0x66u); cw.WriteU30(mnScrollbar);
    cw.WriteU8(0x26u);
    cw.WriteU8(0x61u); cw.WriteU30(mnVisible);

    // this.ButtonTypes = new Vector.<ButtonData>(opts.size());
    cw.WriteU8(0xD0u);
    cw.WriteU8(0x5Du); cw.WriteU30(mnVecFind);
    cw.WriteU8(0x66u); cw.WriteU30(mnVecGet);
    cw.WriteU8(0x60u); cw.WriteU30(mnButtonData);
    cw.WriteU8(0x53u); cw.WriteU30(1u);
    cw.WritePushSmallInt(static_cast<uint32_t>(opts.size()));
    cw.WriteU8(0x42u); cw.WriteU30(1u);

    for (size_t i = 0; i < opts.size(); ++i) {
        const auto& opt = opts[i];
        cw.WriteU8(0x2Au); // dup (vector)
        cw.WritePushSmallInt(static_cast<uint32_t>(i)); // index
        cw.WriteU8(0x5Du); cw.WriteU30(mnButtonData); // findpropstrict ButtonData

        if (opt.kind == WheelOptKind::Divider) {
            cw.WritePushSmallInt(0u);
            cw.WriteU8(0x2Cu); cw.WriteU30(strEmpty);
            cw.WriteU8(0x2Cu); cw.WriteU30(strIsDivider);
            cw.WriteU8(0x26u); // pushtrue
            cw.WriteU8(0x55u); cw.WriteU30(1u); // newobject 1
            cw.WriteU8(0x4Au); cw.WriteU30(mnButtonData); cw.WriteU30(3u);
            cw.WriteU8(0x61u); cw.WriteU30(mnVecIndexSet);
            continue;
        }

        const uint32_t strKey = abc.FindOrAddString(opt.key);
        const uint32_t strLbl = abc.FindOrAddString(opt.label);
        const uint32_t strDsc = abc.FindOrAddString(opt.desc);

        cw.WritePushSmallInt(static_cast<uint32_t>(i)); // id
        cw.WriteU8(0x2Cu); cw.WriteU30(strLbl); // label

        uint32_t propCount = 0;
        if (opt.kind == WheelOptKind::Toggle || opt.kind == WheelOptKind::Choice) {
            cw.WriteU8(0x2Cu); cw.WriteU30(strType);
            cw.WriteU8(0xD0u); cw.WriteU8(0x66u); cw.WriteU30(mnTypeInt);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strInitial);
            cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
            cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
            cw.WriteU8(0x2Cu); cw.WriteU30(strGet);
            cw.WriteU8(0x2Cu); cw.WriteU30(strKey);
            cw.WriteU8(0x46u); cw.WriteU30(mnCall); cw.WriteU30(3u);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strSettings);
            for (const char* ch : opt.choices) {
                cw.WriteU8(0x2Cu); cw.WriteU30(abc.FindOrAddString(ch));
            }
            cw.WriteU8(0x56u); cw.WriteU30(static_cast<uint32_t>(opt.choices.size()));
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strDesc);
            cw.WriteU8(0x2Cu); cw.WriteU30(strDsc);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strWKey);
            cw.WriteU8(0x2Cu); cw.WriteU30(strKey);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strSetter);
            cw.WriteU8(0x40u); cw.WriteU30(mWheelSetter);
            ++propCount;
        } else if (opt.kind == WheelOptKind::Range) {
            cw.WriteU8(0x2Cu); cw.WriteU30(strType);
            cw.WriteU8(0xD0u); cw.WriteU8(0x66u); cw.WriteU30(mnTypeNonPct);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strInitial);
            cw.WriteU8(0x60u); cw.WriteU30(mnExtIf);
            cw.WriteU8(0x2Cu); cw.WriteU30(strWheelMod);
            cw.WriteU8(0x2Cu); cw.WriteU30(strGet);
            cw.WriteU8(0x2Cu); cw.WriteU30(strKey);
            cw.WriteU8(0x46u); cw.WriteU30(mnCall); cw.WriteU30(3u);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strRange);
            cw.WriteU8(0x2Fu); cw.WriteU30(abc.FindOrAddDouble(opt.rangeMin));
            cw.WriteU8(0x2Fu); cw.WriteU30(abc.FindOrAddDouble(opt.rangeMax));
            cw.WriteU8(0x56u); cw.WriteU30(2u);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strMulInc);
            cw.WriteU8(0x2Fu); cw.WriteU30(abc.FindOrAddDouble(opt.step));
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strMulDisp);
            cw.WriteU8(0x2Fu); cw.WriteU30(abc.FindOrAddDouble(opt.displayMult));
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strDesc);
            cw.WriteU8(0x2Cu); cw.WriteU30(strDsc);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strWKey);
            cw.WriteU8(0x2Cu); cw.WriteU30(strKey);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strSetter);
            cw.WriteU8(0x40u); cw.WriteU30(mWheelSetter);
            ++propCount;
        } else {
            cw.WriteU8(0x2Cu); cw.WriteU30(strType);
            cw.WriteU8(0xD0u); cw.WriteU8(0x66u); cw.WriteU30(mnTypeButton);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strDesc);
            cw.WriteU8(0x2Cu); cw.WriteU30(strDsc);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strWAct);
            cw.WriteU8(0x2Cu); cw.WriteU30(strKey);
            ++propCount;

            cw.WriteU8(0x2Cu); cw.WriteU30(strButtonAction);
            cw.WriteU8(0x40u); cw.WriteU30(mWheelAction);
            ++propCount;
        }

        cw.WriteU8(0x55u); cw.WriteU30(propCount);
        cw.WriteU8(0x4Au); cw.WriteU30(mnButtonData); cw.WriteU30(3u);
        cw.WriteU8(0x61u); cw.WriteU30(mnVecIndexSet);
    }

    cw.WriteU8(0x68u); cw.WriteU30(mnButtonTypes);

    cw.WriteU8(0xD0u);
    cw.WriteU8(0x40u); cw.WriteU30(mWheelSave);
    cw.WriteU8(0x68u); cw.WriteU30(mnSaveFn);

    cw.WriteU8(0xD0u);
    cw.WriteU8(0x40u); cw.WriteU30(mWheelReset);
    cw.WriteU8(0x68u); cw.WriteU30(mnResetFn);

    cw.WriteU8(0x47u);

    bBuildData->code.insert(bBuildData->code.end(), cw.Buffer().begin(), cw.Buffer().end());
    bBuildData->maxStack = std::max(bBuildData->maxStack, 32u);

    WriteS24At(bBuildData->code, bdCase4FieldOff,
               static_cast<int32_t>(newCaseOff) - static_cast<int32_t>(bdSwitchOff));

    abcOut = SerializeAbc(abc);
    return !abcOut.empty();
}

} // namespace

bool PatchMenuOptionsGfx(const std::vector<uint8_t>& inputGfx,
                         std::vector<uint8_t>& outputGfx,
                         std::string* outError) {
    if (inputGfx.size() < 24) {
        if (outError) *outError = "Input GFX buffer too small.";
        return false;
    }

    const bool isGfx = (inputGfx[0] == 'G' && inputGfx[1] == 'F' && inputGfx[2] == 'X');
    const bool isFws = (inputGfx[0] == 'F' && inputGfx[1] == 'W' && inputGfx[2] == 'S');
    if (!isGfx && !isFws) {
        if (outError) *outError = "Unsupported SWF/GFX signature (expected uncompressed GFX/FWS).";
        return false;
    }

    const uint8_t nbits = static_cast<uint8_t>(inputGfx[8] >> 3);
    const size_t rectBytes = (5u + 4u * static_cast<size_t>(nbits) + 7u) / 8u;
    size_t pos = 8u + rectBytes + 4u;
    if (pos >= inputGfx.size()) {
        if (outError) *outError = "Corrupt SWF header RECT.";
        return false;
    }

    size_t tagStart = SIZE_MAX;
    size_t bodyStart = SIZE_MAX;
    size_t bodyEnd = SIZE_MAX;
    size_t abcStart = SIZE_MAX;
    while (pos + 2 <= inputGfx.size()) {
        const size_t curTagStart = pos;
        const uint16_t tagCl = static_cast<uint16_t>(inputGfx[pos]) |
                               (static_cast<uint16_t>(inputGfx[pos + 1]) << 8);
        pos += 2;
        const uint16_t tagCode = static_cast<uint16_t>(tagCl >> 6);
        uint32_t tagLen = static_cast<uint32_t>(tagCl & 0x3Fu);
        if (tagLen == 0x3Fu) {
            if (pos + 4 > inputGfx.size()) {
                if (outError) *outError = "Truncated SWF long tag header.";
                return false;
            }
            std::memcpy(&tagLen, inputGfx.data() + pos, 4);
            pos += 4;
        }
        if (pos + tagLen > inputGfx.size()) {
            if (outError) *outError = "Truncated SWF tag body.";
            return false;
        }
        if (tagCode == 82u) {
            if (tagLen <= 5u) {
                if (outError) *outError = "Invalid DoABC tag length.";
                return false;
            }
            size_t nulPos = pos + 4u;
            while (nulPos < pos + tagLen && inputGfx[nulPos] != 0) ++nulPos;
            if (nulPos >= pos + tagLen) {
                if (outError) *outError = "Unterminated DoABC name.";
                return false;
            }
            tagStart = curTagStart;
            bodyStart = pos;
            abcStart = nulPos + 1u;
            bodyEnd = pos + tagLen;
            break;
        }
        pos += tagLen;
    }

    if (tagStart == SIZE_MAX || abcStart >= bodyEnd) {
        if (outError) *outError = "DoABC tag (82) not found in menu_options.gfx.";
        return false;
    }

    std::vector<uint8_t> patchedAbc;
    if (!PatchAbcBinary(inputGfx.data() + abcStart, bodyEnd - abcStart, patchedAbc, outError)) {
        return false;
    }

    const size_t doAbcPrefixLen = abcStart - bodyStart;
    const uint32_t newTagBodyLen = static_cast<uint32_t>(doAbcPrefixLen + patchedAbc.size());

    outputGfx.clear();
    outputGfx.reserve(inputGfx.size() + patchedAbc.size());

    outputGfx.insert(outputGfx.end(), inputGfx.begin(), inputGfx.begin() + static_cast<ptrdiff_t>(tagStart));

    const uint16_t longTagCl = static_cast<uint16_t>((82u << 6) | 0x3Fu);
    outputGfx.push_back(static_cast<uint8_t>(longTagCl & 0xFFu));
    outputGfx.push_back(static_cast<uint8_t>((longTagCl >> 8) & 0xFFu));
    outputGfx.push_back(static_cast<uint8_t>(newTagBodyLen & 0xFFu));
    outputGfx.push_back(static_cast<uint8_t>((newTagBodyLen >> 8) & 0xFFu));
    outputGfx.push_back(static_cast<uint8_t>((newTagBodyLen >> 16) & 0xFFu));
    outputGfx.push_back(static_cast<uint8_t>((newTagBodyLen >> 24) & 0xFFu));

    outputGfx.insert(outputGfx.end(),
                     inputGfx.begin() + static_cast<ptrdiff_t>(bodyStart),
                     inputGfx.begin() + static_cast<ptrdiff_t>(abcStart));
    outputGfx.insert(outputGfx.end(), patchedAbc.begin(), patchedAbc.end());
    outputGfx.insert(outputGfx.end(), inputGfx.begin() + static_cast<ptrdiff_t>(bodyEnd), inputGfx.end());

    const uint32_t totalLen = static_cast<uint32_t>(outputGfx.size());
    std::memcpy(outputGfx.data() + 4, &totalLen, 4);
    return true;
}

} // namespace MafiaWheel::UI
