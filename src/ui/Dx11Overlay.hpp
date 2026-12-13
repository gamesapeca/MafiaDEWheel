#pragma once

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>

namespace MafiaWheel::UI {

class Dx11Overlay {
public:
    static bool Initialize();
    static void Shutdown();
    static bool IsOpen();
    static void SetOpen(bool open);
};

} // namespace MafiaWheel::UI
