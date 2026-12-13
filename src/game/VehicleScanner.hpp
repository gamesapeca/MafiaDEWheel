#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace MafiaWheel::Game {

struct ResolvedVTable {
    std::string label;
    std::string rttiName;
    uintptr_t vtable = 0;
    size_t slots = 0;
};

class VehicleScanner {
public:
    static void Initialize();
    static std::vector<ResolvedVTable> GetResolvedSnapshot();
};

} // namespace MafiaWheel::Game
