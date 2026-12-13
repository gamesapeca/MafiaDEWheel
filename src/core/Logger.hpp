#pragma once

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>
#include <string>

namespace MafiaWheel::Core {

class Logger {
public:
    static void Initialize(HMODULE moduleHandle);
    static void Shutdown();
    static void Info(const char* fmt, ...);
    static void Error(const char* fmt, ...);
};

} // namespace MafiaWheel::Core
