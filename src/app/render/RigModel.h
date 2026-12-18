#pragma once

#include "character/Rig.h"
#include "render/CharacterMesh.h"
#include "render/Renderer.h"
#include "sim/Simulator.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace rd {

// A rig's model scaled, turned and moved as the rig says, in metres with +Y up and facing +Z.
bool loadPlacedModel(const Rig &rig, Model &out, std::string &error);
MeshData placeModel(const MeshData &raw, const Rig &rig);

// A model bound to the body: each vertex follows one part, or two near a joint, held in each
// part's rest body space.
struct SkinnedModel {
    struct Influence {
        int part[2] = {0, 0};
        float weight[2] = {1, 0};
        Vec3 pos[2];
        Vec3 normal[2];
        float uv[2] = {0, 0};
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

// A model's materials on the GPU.
class ModelLook {
public:
    void upload(const Model &model);
    // Draws one copy of the model. Parts with no texture or colour of their own take `plain`;
    // `highlight` blends everything towards a colour by its alpha.
    void push(RenderList &out, const Mesh &mesh, const Mat44 &at, Vec4 plain, Vec4 highlight, float alpha) const;

private:
    struct Material {
        Vec4 colour;
        float cutoff = 0.0f;
        bool own = false; // has a texture or a colour of its own
        std::unique_ptr<Texture> texture;
    };
    std::vector<ModelGroup> mGroups;
    std::vector<Material> mMaterials;
};

} // namespace rd
