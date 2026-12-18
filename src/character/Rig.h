#pragma once

#include "character/CharacterDef.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace rd {

// A custom character: the standard twenty-joint body fitted to an imported model. Joints are
// placed on the model as it stands in its file (arms out, arms down, whatever pose it was made
// in); the body built from it keeps the standard character's rest pose, so every behaviour,
// pose and clip works on it unchanged.
struct Rig {
    std::string name = "Custom character";
    std::string model;          // glTF or GLB file
    float modelScale = 1.0f;    // model units to metres
    float modelYaw = 0.0f;      // radians about +Y, so the model faces +Z
    bool modelZUp = false;
    Vec3 modelOffset = Vec3::sZero(); // after scaling and turning
    // Joint positions on the placed model.
    std::array<Vec3, kNumParts> joints{};
    // Collision shapes in rest body space, the same kinds as the standard character's. Empty
    // means scaled from the standard character.
    std::array<std::vector<ShapeDef>, kNumParts> shapes;
    float mass = 80.0f;
    float strength = 1.0f;
};

// How each part of a rig is moved from the model's pose into the rest pose: a model-space point
// q on part p sits at rotation[p] * (q - rig.joints[p]) in the part's rest body space.
struct RigFrames {
    std::array<Quat, kNumParts> rotation;
    std::array<Vec3, kNumParts> restPivot;
};

RigFrames rigFrames(const Rig &rig);
// The standard joints scaled to a model's height, arms down or out to the sides.
std::array<Vec3, kNumParts> guessJoints(float height, float groundY, bool armsOut);
// The standard collision shapes scaled to the rig's proportions.
std::array<std::vector<ShapeDef>, kNumParts> defaultShapes(const Rig &rig);
CharacterDef buildCharacterDef(const Rig &rig);

bool saveRig(const Rig &rig, const std::string &path, std::string *error = nullptr);
bool loadRig(Rig &rig, const std::string &path, std::string *error = nullptr);

// The body for a scene character: the standard one for an empty path, otherwise the rig's,
// reloaded when the file changes. Falls back to the standard body if the rig will not load.
std::shared_ptr<const CharacterDef> characterDefFor(const std::string &rigPath);

} // namespace rd
