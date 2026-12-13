#include "Logger.hpp"
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <share.h>

namespace MafiaWheel::Core {

namespace {
std::mutex g_logMutex;
FILE* g_logFile = nullptr;

void WriteFormatted(const char* level, const char* fmt, va_list args) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (!g_logFile) {
        return;
    }

    SYSTEMTIME st{};
    GetLocalTime(&st);
    std::fprintf(g_logFile, "[%02u:%02u:%02u.%03u] [%s] ",
                 st.wHour, st.wMinute, st.wSecond, st.wMilliseconds, level);
    std::vfprintf(g_logFile, fmt, args);
    std::fputc('\n', g_logFile);
    std::fflush(g_logFile);
}
} // namespace

void Logger::Initialize(HMODULE moduleHandle) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_logFile) {
        return;
    }

    wchar_t modulePath[MAX_PATH]{};
    GetModuleFileNameW(moduleHandle, modulePath, MAX_PATH);
    std::filesystem::path logPath = std::filesystem::path(modulePath).parent_path() / L"MafiaDEWheel.log";

    g_logFile = _wfsopen(logPath.c_str(), L"w", _SH_DENYNO);
    if (g_logFile) {
        std::fprintf(g_logFile, "=== MafiaDEWheel Log Started ===\n");
        std::fflush(g_logFile);
    }
}

void Logger::Shutdown() {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_logFile) {
        std::fprintf(g_logFile, "=== MafiaDEWheel Log Closed ===\n");
        std::fclose(g_logFile);
        g_logFile = nullptr;
    }
}

void Logger::Info(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteFormatted("INFO", fmt, args);
    va_end(args);
}

void Logger::Error(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteFormatted("ERROR", fmt, args);
    va_end(args);
}

} // namespace MafiaWheel::Core
