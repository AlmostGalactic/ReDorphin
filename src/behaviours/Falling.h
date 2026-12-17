#pragma once

#include "behaviours/Behaviour.h"

namespace rd {

// Direction the character is toppling in, on the ground plane. Zero when not falling.
Vec3 fallDirection(const SimCharacter &ch);
bool isFalling(const SimCharacter &ch);

// Puts the hands out towards where the upper body will land and lets the elbows give on impact.
struct CatchFallArms {
    float armsApart = 0.5f;
    float armsSpeed = 0.7f;
    float armsStrength = 0.7f;
    float groundHeight = 0.0f;

    void drive(BehaviourContext &ctx, Muscles &m, Vec3 fallDir);

private:
    float mImpactTime = -1.0f;
    float mElapsed = 0.0f;
};

float predictGround(const SimCharacter &ch, const ParamValues &p, float fallback = 0.0f);

} // namespace rd
