#pragma once

#include "character/CharacterDef.h"
#include "character/Pose.h"

#include <string>
#include <vector>

namespace rd {

// An animation mapped onto a character: one pose per frame.
struct Clip {
    float frameTime = 1.0f / 30.0f;
    std::vector<Pose> frames;

    float duration() const { return frames.empty() ? 0.0f : frameTime * float(frames.size() - 1); }
    // The pose `t` seconds in, between frames. Past the end it holds the last frame, or wraps
    // round when looping.
    Pose sample(float t, bool loop) const;
};

// Reads a BVH file and maps its skeleton onto `def`. Joints are matched by their usual names
// (Mixamo, CMU, ReDorphin's own export and the like) and the spine by the chain from the hips to
// the neck, so any number of spine bones will do. Rest poses may differ, a T-pose for one; bones
// are matched by direction. The clip is scaled to the character by leg length.
bool loadBvhClip(const CharacterDef &def, const std::string &path, Clip &out, std::string *error = nullptr);

} // namespace rd
