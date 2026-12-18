#pragma once

#include "character/Rig.h"
#include "render/Meshes.h"
#include "sim/Simulator.h"

#include <array>
#include <string>
#include <vector>

namespace rd {

// A rig's model scaled, turned and moved as the rig says, in metres with +Y up and facing +Z.
bool loadPlacedModel(const Rig &rig, MeshData &out, std::string &error);
MeshData placeModel(const MeshData &raw, const Rig &rig);

// A model bound to the body: each vertex follows one part, or two near a joint, held in each
// part's rest body space.
struct SkinnedModel {
    struct Influence {
        int part[2] = {0, 0};
        float weight[2] = {1, 0};
        Vec3 pos[2];
        Vec3 normal[2];
    };
    std::vector<Influence> vertices;
    std::vector<uint32_t> indices;
};

// The part each vertex of a placed model belongs to most.
std::vector<int> assignParts(const Rig &rig, const MeshData &placed);
SkinnedModel bindModel(const Rig &rig, const MeshData &placed);
void skinModel(const SkinnedModel &model, const std::array<BodyXform, kNumParts> &bodies, std::vector<Vertex> &out);
// Collision shapes that fill out the model, the same kinds as the standard character's.
std::array<std::vector<ShapeDef>, kNumParts> fitShapes(const Rig &rig, const MeshData &placed);

} // namespace rd
