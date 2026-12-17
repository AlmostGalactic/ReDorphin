#pragma once

#include "behaviours/Behaviour.h"

namespace rd::control {

// World position of a point given in rest-pose coordinates, carried along by part `frame`.
Vec3 attached(const SimCharacter &ch, Part frame, Vec3 restPoint);

// Local rotation of `p` that gives it world rotation `worldRot`, given its parent's current
// rotation (or `parentWorld` when the parent is also being posed).
Quat localFor(const SimCharacter &ch, Part p, Quat worldRot);
Quat localFor(Quat parentWorld, Quat worldRot);

TwoBoneResult armTo(const SimCharacter &ch, Side s, Vec3 wristTarget, Vec3 pole, float reach = 0.98f);
TwoBoneResult legTo(const SimCharacter &ch, Side s, Vec3 ankleTarget, Vec3 pole, float reach = 0.98f);

// Middle of the sole, on the ground plane under the foot.
Vec3 soleCentre(const SimCharacter &ch, Side s);
Vec3 restSoleCentre(const CharacterDef &def, Side s);

// Angle between the trunk axis (pelvis to upper spine) and the vertical.
float trunkTilt(const SimCharacter &ch);
Vec3 trunkAxis(const SimCharacter &ch);

bool airborne(const SimCharacter &ch);

// Maps the 0..1 "speed" behaviour variables onto how long a movement takes.
float speedToSeconds(float speed);

// Interpolates joints from the pose they had when a behaviour started towards a goal.
class Tween {
public:
    void capture(const SimCharacter &ch) { mStart = ch.currentPose(); }
    void capture(const Pose &p) { mStart = p; }
    const Pose &start() const { return mStart; }
    Quat at(Part p, Quat goal, float alpha) const { return slerp(mStart.local[idx(p)], goal, alpha); }

private:
    Pose mStart;
};

// Rotation noise used by behaviours with a "Noise level" variable.
class JointNoise {
public:
    void seed(uint32_t s);
    Quat sample(int joint, float time, float amplitude) const;

private:
    SmoothNoise mNoise[3];
};

} // namespace rd::control
