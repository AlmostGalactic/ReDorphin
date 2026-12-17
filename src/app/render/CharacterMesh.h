#pragma once

#include "character/CharacterDef.h"
#include "render/Meshes.h"

#include <array>

namespace rd {

// Smooth display body for the standard character, one mesh per mass object, in each body's
// local space. `trim` holds the joint caps, hands and torso pads drawn in the second colour; it
// is empty for parts without any. Purely visual: collision uses the character definition.
struct MannequinMeshes {
    std::array<MeshData, kNumParts> body;
    std::array<MeshData, kNumParts> trim;
};

MannequinMeshes mannequinMeshes(const CharacterDef &def);

} // namespace rd
