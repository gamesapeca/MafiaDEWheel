#include "RttiScanner.hpp"
#include <cstring>

namespace MafiaWheel::Game {

namespace {

struct MsvcRttiCompleteObjectLocator64 {
    uint32_t signature;        // 1 on x64
    uint32_t offset;
    uint32_t cdOffset;
    uint32_t pTypeDescriptor;  // RVA
    uint32_t pClassDescriptor; // RVA
    uint32_t pSelf;            // RVA to itself
};

bool IsReadablePtr(uintptr_t addr, size_t size) {
    MEMORY_BASIC_INFORMATION mbi{};
    if (!VirtualQuery(reinterpret_cast<const void*>(addr), &mbi, sizeof(mbi))) {
        return false;
    }
    if (mbi.State != MEM_COMMIT) return false;
    const DWORD prot = mbi.Protect & 0xFF;
    const bool readable = (prot == PAGE_READONLY || prot == PAGE_READWRITE ||
                           prot == PAGE_EXECUTE_READ || prot == PAGE_EXECUTE_READWRITE);
    return readable && (addr + size <= reinterpret_cast<uintptr_t>(mbi.BaseAddress) + mbi.RegionSize);
}

bool IsExecutablePtr(uintptr_t addr) {
    MEMORY_BASIC_INFORMATION mbi{};
    if (!VirtualQuery(reinterpret_cast<const void*>(addr), &mbi, sizeof(mbi))) {
        return false;
    }
    if (mbi.State != MEM_COMMIT) return false;
    const DWORD prot = mbi.Protect & 0xFF;
    return prot == PAGE_EXECUTE || prot == PAGE_EXECUTE_READ ||
           prot == PAGE_EXECUTE_READWRITE || prot == PAGE_EXECUTE_WRITECOPY;
}

} // namespace

uintptr_t RttiScanner::FindVTable(const char* rttiName) {
    if (!rttiName) return 0;

    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
    if (!base) return 0;

    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) return 0;
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) return 0;

    const auto* sections = IMAGE_FIRST_SECTION(nt);
    const size_t nameLen = std::strlen(rttiName) + 1;

    // 1. Locate TypeDescriptor in .data/.rdata (name string sits at +0x10 inside x64 TypeDescriptor)
    uint32_t tdRva = 0;
    for (WORD s = 0; s < nt->FileHeader.NumberOfSections && !tdRva; ++s) {
        const auto& sec = sections[s];
        if ((sec.Characteristics & IMAGE_SCN_MEM_READ) == 0) continue;
        const uintptr_t start = base + sec.VirtualAddress;
        const size_t size = sec.Misc.VirtualSize;
        if (size < nameLen + 0x10) continue;

        const auto* bytes = reinterpret_cast<const uint8_t*>(start);
        for (size_t i = 0x10; i + nameLen <= size; ++i) {
            if (bytes[i] == static_cast<uint8_t>(rttiName[0]) &&
                std::memcmp(bytes + i, rttiName, nameLen) == 0) {
                tdRva = static_cast<uint32_t>((start + i - 0x10) - base);
                break;
            }
        }
    }
    if (!tdRva) return 0;

    // 2. Locate RTTICompleteObjectLocator matching tdRva and pSelf == colRva
    uintptr_t colAddr = 0;
    for (WORD s = 0; s < nt->FileHeader.NumberOfSections && !colAddr; ++s) {
        const auto& sec = sections[s];
        if ((sec.Characteristics & IMAGE_SCN_MEM_READ) == 0) continue;
        const uintptr_t start = base + sec.VirtualAddress;
        const size_t size = sec.Misc.VirtualSize;
        if (size < sizeof(MsvcRttiCompleteObjectLocator64)) continue;

        for (size_t i = 0; i + sizeof(MsvcRttiCompleteObjectLocator64) <= size; i += 4) {
            const auto* col = reinterpret_cast<const MsvcRttiCompleteObjectLocator64*>(start + i);
            const uint32_t selfRva = static_cast<uint32_t>((start + i) - base);
            if (col->signature == 1 &&
                col->offset == 0 &&
                col->pTypeDescriptor == tdRva &&
                col->pSelf == selfRva) {
                colAddr = start + i;
                break;
            }
        }
    }
    if (!colAddr) return 0;

    // 3. Locate pointer to colAddr in .rdata; vtable begins immediately after it (+8)
    for (WORD s = 0; s < nt->FileHeader.NumberOfSections; ++s) {
        const auto& sec = sections[s];
        if ((sec.Characteristics & IMAGE_SCN_MEM_READ) == 0) continue;
        const uintptr_t start = base + sec.VirtualAddress;
        const size_t size = sec.Misc.VirtualSize;
        if (size < sizeof(uintptr_t) * 2) continue;

        for (size_t i = 0; i + sizeof(uintptr_t) * 2 <= size; i += sizeof(uintptr_t)) {
            const uintptr_t val = *reinterpret_cast<const uintptr_t*>(start + i);
            if (val == colAddr) {
                const uintptr_t candidateVtable = start + i + sizeof(uintptr_t);
                if (IsReadablePtr(candidateVtable, sizeof(uintptr_t)) &&
                    IsExecutablePtr(*reinterpret_cast<const uintptr_t*>(candidateVtable))) {
                    return candidateVtable;
                }
            }
        }
    }

    return 0;
}

size_t RttiScanner::CountVTableSlots(uintptr_t vtableAddr, size_t maxSlots) {
    if (!vtableAddr) return 0;
    size_t count = 0;
    for (size_t i = 0; i < maxSlots; ++i) {
        const uintptr_t slotAddr = vtableAddr + i * sizeof(uintptr_t);
        if (!IsReadablePtr(slotAddr, sizeof(uintptr_t))) break;
        const uintptr_t fn = *reinterpret_cast<const uintptr_t*>(slotAddr);
        if (!IsExecutablePtr(fn)) break;
        ++count;
    }
    return count;
}

} // namespace MafiaWheel::Game
