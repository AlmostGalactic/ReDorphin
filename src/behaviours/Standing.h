#pragma once

#include "behaviours/Behaviour.h"

namespace rd {

struct StandState {
    bool feetDown[2] = {false, false};
    bool upright = false;
    Vec3 com = Vec3::sZero();
    Vec3 comVel = Vec3::sZero();
    Vec3 capture = Vec3::sZero();  // where the body would come to rest over (instantaneous capture point)
    Vec3 support = Vec3::sZero();  // centre of the feet in contact
    Vec3 target = Vec3::sZero();   // where the controller wants the capture point
    Vec3 error = Vec3::sZero();    // capture - target, horizontal
    float imbalance = 0.0f;        // |error| in metres
    float outside = 0.0f;          // how far the capture point lies beyond the feet, in metres
    float ground = 0.0f;

    bool anyFootDown() const { return feetDown[0] || feetDown[1]; }
    bool bothFeetDown() const { return feetDown[0] && feetDown[1]; }
};

// Keeps a character standing by driving the legs so the pelvis sits upright above the feet,
// shifting it against the capture-point error. All support comes from joint torques acting
// through the feet; nothing pushes the body from outside.
class StandingController {
public:
    float pelvisHeight = 1.0f;   // 0 = deep knee bend, 1 = nearly straight legs
    Vec3 comOffset = Vec3::sZero();
    float pitchOffset = 0.0f;
    float legStiffness = 0.9f;
    float trunkStiffness = 0.75f;
    float feedback = 1.0f;
    Vec3 extraMassPos = Vec3::sZero(); // carried props, folded into the centre of mass
    float extraMass = 0.0f;
    float maxDorsiflex = 0.35f; // ankle; more only when soaking up a landing
    // Standing back up: leg damping, how fast the pelvis may rise and whether it stays low enough
    // for the feet to be reached. A jump landing wants springy legs that push straight back up.
    float legDamping = 2.5f;
    float riseSpeed = 0.35f;
    bool reachLimit = true;
    // Standing at ease: a sway added to where the balance is held, the weight on one leg with the
    // pelvis dropping on the other side, and breathing in the chest. See Reflexes::Idle.
    Vec3 sway = Vec3::sZero();
    float weight = 0.0f;
    float breath = 0.0f;
    // Bending to reach something low or far: the trunk tipped from the hips, in radians, towards
    // `stoopYaw` from straight ahead. The balance moves the hips back to keep the weight over the
    // feet.
    float stoop = 0.0f;
    float stoopYaw = 0.0f;
    // A leg left free, 0 = left, 1 = right: the weight is held over the other foot.
    int freeLeg = -1;
    float freeShift = 0.0f; // how far the weight has been moved over, 0..1

    StandState measure(const SimCharacter &ch) const;

    // Drives the legs in contact (or `stance` only, if set) and the trunk.
    void drive(SimCharacter &ch, Muscles &m, const StandState &s, int stanceOnly = -1, float lean = 0.0f);

    Quat heading = Quat::sIdentity();
    bool headingSet = false;
    void updateHeading(const SimCharacter &ch, float dt, bool locked);

private:
    float mDt = 1.0f / 120.0f;
    int mFrame = 0;
    int mDrivenFrame = -2;
    float mHeight = 0.0f; // the pelvis height aimed for while standing on both feet
};

} // namespace rd
