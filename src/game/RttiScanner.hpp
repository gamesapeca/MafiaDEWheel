#pragma once

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>
#include <cstdint>
#include <vector>

namespace MafiaWheel::Game {

class RttiScanner {
public:
    static uintptr_t FindVTable(const char* rttiName);
    static size_t CountVTableSlots(uintptr_t vtableAddr, size_t maxSlots = 64);
};

} // namespace MafiaWheel::Game
