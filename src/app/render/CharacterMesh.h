#pragma once

#include "character/CharacterDef.h"
#include "render/Meshes.h"

#include <array>
#include <string>

namespace rd {

// Display meshes for the standard character, one per mass object in that body's local space.
// `body` is drawn in the character colour and `trim` (the model's joint pieces) in the trim
// colour. Purely visual: collision uses the shapes in the character definition.
struct MannequinMeshes {
    std::array<MeshData, kNumParts> body;
    std::array<MeshData, kNumParts> trim;
};

// Every triangle mesh in a glTF or GLB file, in the file's own space.
bool readModelMesh(const std::string &path, MeshData &out, std::string &error);

// Loads the segmented mannequin model (assets/characters/mannequin.gltf) and places each of its
// pieces on the body it belongs to, posed and proportioned to match `def`.
bool loadMannequin(const CharacterDef &def, const std::string &path, MannequinMeshes &out, std::string &error);

} // namespace rd
