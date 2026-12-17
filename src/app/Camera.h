#pragma once

#include "core/MathUtil.h"

namespace rd {

// Orbit camera: turns around a target point, which can follow a character.
class Camera {
public:
    Vec3 target = Vec3(0, 0.95f, 0);
    float yaw = 0.6f;    // radians about +Y, 0 looks along -Z
    float pitch = 0.18f; // radians above the horizon
    float distance = 4.2f;
    float fovY = 40.0f * kDeg;

    Vec3 eye() const;
    Mat44 view() const;
    Mat44 projection(float aspect) const;

    void orbit(float dx, float dy);
    void pan(float dx, float dy, float viewportHeight);
    void zoom(float steps);
    // World-space ray through a point of the viewport given in [-1, 1] coordinates (y up).
    void ray(float ndcX, float ndcY, float aspect, Vec3 &origin, Vec3 &dir) const;
    // Smoothly moves the target towards a point; used by follow mode.
    void follow(Vec3 point, float dt);
};

} // namespace rd
