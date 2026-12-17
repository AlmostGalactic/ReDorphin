#pragma once

#include "render/Renderer.h"
#include "sim/Simulator.h"

#include <map>
#include <memory>

namespace rd {

struct SceneDrawOptions {
    int selectedCharacter = -1;
    int selectedProp = -1;
    ObjectRef hovered;
    bool showDebug = true;
    bool showCollision = false;
    float ghostAlpha = 0.0f; // > 0 draws the frame as a translucent ghost instead
};

// Turns frame buffer states into draw items. Owns the meshes for the character's collision
// volumes and for props.
class SceneDraw {
public:
    void init();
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
