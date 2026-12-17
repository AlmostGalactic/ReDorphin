#pragma once

#include "render/Renderer.h"
#include "sim/Simulator.h"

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
    void addFrame(RenderList &out, const Scene &scene, const FrameState &frame, const SceneDrawOptions &opt);
    void addForceMarkers(RenderList &out, const Scene &scene, const FrameState &frame, int frameIndex);

private:
    const Mesh &propMesh(const PropInstance &p);

    std::array<Mesh, kNumParts> mBody;
    std::array<Mesh, kNumParts> mTrim;
    std::array<std::vector<Mesh>, kNumParts> mCollision;
    std::map<std::tuple<int, float, float, float>, std::unique_ptr<Mesh>> mProps;
};

Vec4 colourFromAbgr(uint32_t c);

} // namespace rd
