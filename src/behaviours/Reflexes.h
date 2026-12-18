#pragma once

#include "behaviours/Behaviour.h"

#include <deque>

namespace rd {

// The always-on layer under every behaviour. It senses the body with a short neural delay and
// drives the resting muscles from how threatened the character is, so a character that nothing
// else is driving still rights its head, braces, curls and reaches for whatever it is about to
// hit. Behaviours write over it at higher drive levels.
class Reflexes {
public:
    void reset(uint32_t seed);
    void update(SimCharacter &ch, PhysicsWorld &world, float tone, float dt);

    // 0 = calm, 1 = about to hit something hard. Both are as the character perceives them.
    float threat() const { return mThreat; }
    float impact() const { return mImpact; }
    bool hasImpact() const { return mHaveImpact; }
    Vec3 impactPoint() const { return mImpactPoint; }
    Vec3 impactNormal() const { return mImpactNormal; }
    float timeToImpact() const { return mTimeToImpact; }

private:
    struct Sensed {
        float time = 0;
        Vec3 pos[3];
        Vec3 vel[3];
        Vec3 trunkSpin = Vec3::sZero();
        Vec3 comVel = Vec3::sZero();
        float support = 0;
        int contacts = 0;
    };

    Sensed sense(const SimCharacter &ch) const;
    const Sensed &perceived() const;
    float predictImpact(const SimCharacter &ch, PhysicsWorld &world, const Sensed &s);
    void driveHead(SimCharacter &ch, const Sensed &s, float tone);
    void driveArms(SimCharacter &ch, float tone);
    void driveTrunkAndLegs(SimCharacter &ch, float tone);

    float mTime = 0;
    std::deque<Sensed> mHistory;

    float mThreat = 0;
    float mImpact = 0;
    float mUnsupported = 0;
    float mHandLoad[2] = {0, 0};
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
    int mLeadArm = 0;
    SmoothNoise mNoise[4];
};

} // namespace rd
