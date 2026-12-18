#pragma once

#include "character/CharacterDef.h"

namespace rd {

// Joint rotations relative to the rest pose, each expressed in its parent's body space.
// local[Pelvis] is the world rotation of the root.
struct Pose {
    std::array<Quat, kNumParts> local;
    Vec3 rootPos = Vec3::sZero();

    Pose() { local.fill(Quat::sIdentity()); }
};

struct WorldPose {
    std::array<Vec3, kNumParts> pos;  // joint pivots
    std::array<Quat, kNumParts> rot;

    Vec3 pointOn(const CharacterDef &def, Part p, Vec3 restPoint) const
    {
        return pos[idx(p)] + rot[idx(p)] * (restPoint - def.part(p).pivot);
    }
};

WorldPose forwardKinematics(const CharacterDef &def, const Pose &pose);
Pose localPose(const CharacterDef &def, const WorldPose &world);

// Character-relative poses used as behaviour building blocks.
Pose restPose();
Pose relaxedStandingPose();
// Where each joint settles with its muscles slack; a non-zero seed varies the angles side to side.
Pose restingPose(uint32_t seed = 0);

Pose blendPoses(const Pose &a, const Pose &b, float t);

struct TwoBoneResult {
    Quat upperLocal;
    Quat lowerLocal;
    bool reached;
};

// Analytic IK for an arm or a leg. `parentWorld` is the world rotation of the limb's parent
// body (clavicle or pelvis), `rootPivot` the world position of the shoulder or hip. `pole`
// is the world direction the elbow or knee should point towards. `reach` in (0, 1] limits
// how straight the limb may get.
TwoBoneResult solveTwoBone(const CharacterDef &def, Limb limb, Quat parentWorld, Vec3 rootPivot, Vec3 target,
                           Vec3 pole, float reach = 0.98f);

// A joint's local rotation as the angles its limits are set in: twist, swing about Y, swing
// about Z.
Vec3 limitAngles(const JointDef &j, Quat local);

} // namespace rd
