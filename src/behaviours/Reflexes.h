#pragma once

#include "behaviours/Behaviour.h"

#include <deque>

namespace rd {

// What the behaviours running on top ask of the reflexes. Each step's requests are used on the
// next step and then cleared, so they go away with the behaviour. Negative means no preference.
struct ReflexGoals {
    float protect = 0.0f; // how readily the arms go out to meet an impact
    float armsApart = -1.0f;
    float armsSpeed = -1.0f;
    float armsStrength = -1.0f;
    // A reach beyond the arms: how far the trunk tips from the hips, in radians, which way from
    // straight ahead, and how far the knees bend, 0..1.
    float stoop = 0.0f;
    float stoopYaw = 0.0f;
    float squat = 0.0f;
    // A leg wanted for something other than standing, 0 = left, 1 = right: the weight goes onto
    // the other one.
    int freeLeg = -1;
    // How sure a behaviour is that what it is doing will save the body, 0..1: a step that will
    // catch a stumble. The hands only go out for the ground as far as it is not.
    float catching = 0.0f;
};

// The always-on layer under every behaviour. It senses the body with a short neural delay and
// drives the resting muscles from how threatened the character is, so a character that nothing
// else is driving still rights its head, braces, curls and reaches for whatever it is about to
// hit. Behaviours write over it at higher drive levels.
class Reflexes {
public:
    void reset(uint32_t seed);
    // `engaged` is whether any behaviour is running on the character; without one the reflexes
    // mostly stand down.
    void update(SimCharacter &ch, PhysicsWorld &world, float tone, bool engaged, float dt);
    // Several behaviours may ask at once; the most insistent request wins.
    void ask(const ReflexGoals &g);

    // 0 = calm, 1 = about to hit something hard. Both are as the character perceives them.
    float threat() const { return mThreat; }
    float impact() const { return mImpact; }
    bool hasImpact() const { return mHaveImpact; }
    Vec3 impactPoint() const { return mImpactPoint; }
    Vec3 impactNormal() const { return mImpactNormal; }
    float timeToImpact() const { return mTimeToImpact; }
    int leadArm() const { return mLeadArm; } // the arm that goes out first, 0 = left
    // The flinch at a sudden jolt, 0..1. Behaviours holding the arms give them over to it.
    float startle() const { return mStartle; }
    const ReflexGoals &goals() const { return mActive; }
    // The leg the weight has been taken off, once whatever is balancing has done so; -1 if none.
    int freeLeg() const { return mFreeLeg; }
    void setFreeLeg(int leg) { mFreeLeg = leg; }
    float startleGain = 0.5f;

    // The small restless movement of someone standing at ease, for a behaviour holding the body
    // up to carry out: the body sways, the weight settles on one leg and then the other, and the
    // chest rises and falls. Fades out under threat.
    struct Idle {
        Vec3 sway = Vec3::sZero(); // horizontal, metres
        float weight = 0.0f;       // -1 = on the right leg, 1 = on the left
        float breath = 0.0f;       // -1 = breathed out, 1 = breathed in
    };
    Idle idle() const;

private:
    struct Sensed {
        float time = 0;
        Vec3 pos[3];
        Vec3 vel[3];
        Vec3 trunkSpin = Vec3::sZero();
        Vec3 com = Vec3::sZero();
        Vec3 comVel = Vec3::sZero();
        Vec3 pivot = Vec3::sZero(); // middle of the soles on the ground
        float footing = 0;          // share of the feet on the ground
        float tilt = 0;
        float support = 0;
        float lying = 0;            // the trunk is down on something rather than held up by the feet
        int contacts = 0;
    };

    Sensed sense(const SimCharacter &ch) const;
    const Sensed &perceived() const;
    float predictImpact(const SimCharacter &ch, PhysicsWorld &world, const Sensed &s);
    void driveHead(SimCharacter &ch, const Sensed &s, float tone);
    void driveArms(SimCharacter &ch, float tone);
    void driveTrunkAndLegs(SimCharacter &ch, float tone);
    void driveStartle(SimCharacter &ch, float tone);
    void relax(SimCharacter &ch, const Sensed &s, float tone, float dt);
    float surprise(const Sensed &s, float dt);

    float mTime = 0;
    std::deque<Sensed> mHistory;
    ReflexGoals mGoals;
    ReflexGoals mActive;
    int mFreeLeg = -1;

    float mThreat = 0;
    float mImpact = 0;
    float mUnsupported = 0;
    float mEngagement = 0;
    float mStartle = 0;
    float mHabituation = 0;
    Vec3 mLastVel = Vec3::sZero();
    Vec3 mLastSpin = Vec3::sZero();
    bool mHaveLast = false;
    float mHandLoad[2] = {0, 0};
    float mRest = 0;
    Pose mLoose; // how the joints hang when the muscles let them go
    float mLet = 0;
    bool mHaveImpact = false;
    Vec3 mImpactPoint = Vec3::sZero();
    Vec3 mImpactNormal = Vec3::sAxisY();
    Vec3 mApproach = Vec3::sZero();
    float mTimeToImpact = 1e9f;

    // Per-character temperament, from the seed.
    float mLatency = 0.1f;
    float mCurlGain = 1.0f;
    float mSpread = 0.2f;
    float mArmLag = 0.1f;
    // Each limb's own share of the alarm, reaching it at its own speed and strength: left arm,
    // right arm, left leg, right leg.
    float mLimbAlarm[4] = {0, 0, 0, 0};
    float mLimbRise[4] = {0.05f, 0.05f, 0.05f, 0.05f};
    float mLimbGain[4] = {1, 1, 1, 1};
    int mLeadArm = 0;
    SmoothNoise mNoise[4];
    SmoothNoise mIdle[5];
    float mBreathPeriod = 4.0f;
};

} // namespace rd
