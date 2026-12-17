#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Math/Mat44.h>

#include <algorithm>
#include <cstdint>

namespace rd {

using JPH::Mat44;
using JPH::Quat;
using JPH::Vec3;
using JPH::Vec4;

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;

inline float clamp01(float v) { return std::clamp(v, 0.0f, 1.0f); }
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float smoothstep(float t)
{
    t = clamp01(t);
    return t * t * (3.0f - 2.0f * t);
}

Quat slerp(Quat a, Quat b, float t);

// Shortest rotation taking unit vector `from` onto unit vector `to`.
Quat rotationBetween(Vec3 from, Vec3 to);

// Rotation of `angle` radians about `axis`; axis need not be normalised.
inline Quat axisAngle(Vec3 axis, float angle)
{
    float len = axis.Length();
    if (len < 1e-6f)
        return Quat::sIdentity();
    return Quat::sRotation(axis / len, angle);
}

// Rotation vector (axis * angle) of q, angle in [-pi, pi].
Vec3 toRotationVector(Quat q);
Quat fromRotationVector(Vec3 v);

// Removes the component of the rotation that is not about the vertical, i.e. returns the heading.
Quat yawOnly(Quat q);

Vec3 horizontal(Vec3 v);

// Small deterministic RNG (xorshift*), used wherever behaviours need noise so that a
// scene with a fixed seed always simulates identically.
class Rng {
public:
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ull) : mState(seed ? seed : 1) {}
    uint64_t next()
    {
        mState ^= mState >> 12;
        mState ^= mState << 25;
        mState ^= mState >> 27;
        return mState * 0x2545F4914F6CDD1Dull;
    }
    float uniform() { return float(next() >> 40) / float(1ull << 24); }
    float signedUniform() { return uniform() * 2.0f - 1.0f; }

private:
    uint64_t mState;
};

// Smooth 1D value noise in [-1, 1]; cheap and good enough to make motion look less mechanical.
class SmoothNoise {
public:
    void seed(uint64_t s);
    float sample(float t) const;

private:
    float mValues[64] = {};
};

} // namespace rd
