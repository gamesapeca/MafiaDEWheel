#pragma once

namespace MafiaWheel::UI {

class NativeOptionsMenu {
public:
    static bool Initialize();
    static void Shutdown();
    static bool IsHooked();
};

} // namespace MafiaWheel::UI
