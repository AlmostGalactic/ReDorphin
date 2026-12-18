#pragma once

#include "character/CharacterDef.h"
#include "render/Meshes.h"

#include <array>
#include <string>
#include <vector>

namespace rd {

// Display meshes for the standard character, one per mass object in that body's local space.
// `body` is drawn in the character colour and `trim` (the model's joint pieces) in the trim
// colour. Purely visual: collision uses the shapes in the character definition.
struct MannequinMeshes {
    std::array<MeshData, kNumParts> body;
    std::array<MeshData, kNumParts> trim;
};

struct ModelMaterial {
    Vec4 colour = Vec4(1, 1, 1, 1); // sRGB
    int width = 0, height = 0;      // base colour image, RGBA, top row first
    std::vector<uint8_t> rgba;
    float cutoff = 0.0f;            // texels less opaque than this are holes
};

// A run of triangles drawn with one material, or none (-1).
struct ModelGroup {
    uint32_t first = 0, count = 0;
    int material = -1;
};

struct Model {
    MeshData mesh;
    std::vector<ModelGroup> groups;
    std::vector<ModelMaterial> materials;
};

// Every triangle mesh in a glTF or GLB file, in the file's own space, with its materials.
bool readModelFile(const std::string &path, Model &out, std::string &error);

// Loads the segmented mannequin model (assets/characters/mannequin.gltf) and places each of its
// pieces on the body it belongs to, posed and proportioned to match `def`.
bool loadMannequin(const CharacterDef &def, const std::string &path, MannequinMeshes &out, std::string &error);

} // namespace rd
