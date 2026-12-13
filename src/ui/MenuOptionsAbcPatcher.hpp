#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace MafiaWheel::UI {

bool PatchMenuOptionsGfx(const std::vector<uint8_t>& inputGfx,
                         std::vector<uint8_t>& outputGfx,
                         std::string* outError = nullptr);

} // namespace MafiaWheel::UI
