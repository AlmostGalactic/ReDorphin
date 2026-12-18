#pragma once

#include "render/Renderer.h"
#include "render/RigModel.h"
#include "sim/Simulator.h"

#include <filesystem>
#include <map>
#include <memory>
#include <string>

namespace rd {

struct SceneDrawOptions {
    int selectedCharacter = -1;
    int selectedProp = -1;
    ObjectRef hovered;
    bool showDebug = true;
    bool showCollision = false;
    float ghostAlpha = 0.0f; // > 0 draws the frame as a translucent ghost instead
};

// Turns frame buffer states into draw items. Owns the meshes for the character's body,
// collision volumes and props.
class SceneDraw {
public:
    // Without the mannequin model the character is drawn with its collision shapes; the return
    // value and `error` say whether that happened.
    bool init(const std::string &mannequinPath, std::string &error);
    // Call once before the frames of each picture are added.
    void beginFrame();
    void addFrame(RenderList &out, const Scene &scene, const FrameState &frame, const SceneDrawOptions &opt);
    void addForceMarkers(RenderList &out, const Scene &scene, const FrameState &frame, int frameIndex);

private:
    // A custom character's look: its model bound to the body, or its collision shapes.
    struct RigLook {
        std::filesystem::file_time_type time;
        std::array<std::vector<Mesh>, kNumParts> collision;
        bool hasModel = false;
        SkinnedModel model;
        ModelLook materials;
        std::vector<std::unique_ptr<Mesh>> skinned; // one per copy drawn in a picture
        size_t used = 0;
    };

    const Mesh &propMesh(const PropInstance &p);
    RigLook &rigLook(const std::string &path);
    const Mesh &skinnedMesh(RigLook &look, const std::array<BodyXform, kNumParts> &bodies);

    std::array<Mesh, kNumParts> mBody;
    std::array<Mesh, kNumParts> mTrim;
    std::array<std::vector<Mesh>, kNumParts> mCollision;
    std::map<std::tuple<int, float, float, float>, std::unique_ptr<Mesh>> mProps;
    std::map<std::string, std::unique_ptr<RigLook>> mRigs;
    std::vector<Vertex> mSkinScratch;
};

Vec4 colourFromAbgr(uint32_t c);

} // namespace rd
