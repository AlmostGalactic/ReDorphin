#pragma once

#include "behaviours/Behaviour.h"

namespace rd {

// Direction the character is toppling in, on the ground plane. Zero when not falling.
Vec3 fallDirection(const SimCharacter &ch);

} // namespace rd
