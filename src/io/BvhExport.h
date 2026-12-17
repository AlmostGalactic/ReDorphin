#pragma once

#include "sim/Simulator.h"

#include <string>

namespace rd {

// Writes one character's frames as BVH (centimetres, Y up, ZXY rotation channels).
bool exportBvh(const CharacterDef &def, const std::vector<FrameState> &frames, int character, int frameRate,
               int firstFrame, int lastFrame, const std::string &path, std::string *error = nullptr);

} // namespace rd
