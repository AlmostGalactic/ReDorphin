#pragma once

#include "behaviours/Behaviour.h"

namespace rd {

// Arm windmilling, shared by Arms Windmill and the balance and stagger behaviours.
struct WindmillArms {
    float shoulderAmp = 0.6f;
    float elbowAmp = 0.8f;
    float velocity = 0.8f;
    float syncOffset = 0.8f;
    float phaseOffset = 0.0f;
    float yxOffset = 0.1f;
    float zxOffset = 0.0f;
    float elbowBend = 0.0f; // held bend the elbow swings around
    bool assist = false;    // only hold the arms, giving way to anything driving them

    void drive(Muscles &m, float time, float strength, float blend);
};

} // namespace rd
