#pragma once

#include "character/CharacterDef.h"
#include "render/Meshes.h"

#include <array>

namespace rd {

// Smooth display body for the standard character, one mesh per mass object, in each body's
// local space. Purely visual: collision uses the shapes in the character definition.
std::array<MeshData, kNumParts> mannequinMeshes(const CharacterDef &def);

} // namespace rd
