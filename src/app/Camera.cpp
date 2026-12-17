#include "Camera.h"

#include "render/Renderer.h"

#include <algorithm>
#include <cmath>

namespace rd {

Vec3 Camera::eye() const
{
    Vec3 offset(std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch));
    return target + offset * distance;
}

Mat44 Camera::view() const { return Mat44::sLookAt(eye(), target, Vec3::sAxisY()); }

Mat44 Camera::projection(float aspect) const
{
    return perspectiveGL(fovY, aspect, std::max(0.02f, distance * 0.01f), 400.0f);
}

void Camera::orbit(float dx, float dy)
{
    yaw -= dx * 0.008f;
    pitch = std::clamp(pitch + dy * 0.008f, -1.45f, 1.45f);
}

void Camera::pan(float dx, float dy, float viewportHeight)
{
    Vec3 forward = (target - eye()).Normalized();
    Vec3 right = forward.Cross(Vec3::sAxisY()).NormalizedOr(Vec3::sAxisX());
    Vec3 up = right.Cross(forward);
    float scale = 2.0f * distance * std::tan(0.5f * fovY) / std::max(viewportHeight, 1.0f);
    target += (-right * dx + up * dy) * scale;
}

void Camera::zoom(float steps) { distance = std::clamp(distance * std::pow(0.88f, steps), 0.3f, 120.0f); }

void Camera::ray(float ndcX, float ndcY, float aspect, Vec3 &origin, Vec3 &dir) const
{
    origin = eye();
    Vec3 forward = (target - origin).Normalized();
    Vec3 right = forward.Cross(Vec3::sAxisY()).NormalizedOr(Vec3::sAxisX());
    Vec3 up = right.Cross(forward);
    float t = std::tan(0.5f * fovY);
    dir = (forward + right * (ndcX * t * aspect) + up * (ndcY * t)).Normalized();
}

void Camera::follow(Vec3 point, float dt)
{
    float k = 1.0f - std::exp(-dt * 6.0f);
    target += (point - target) * k;
}

} // namespace rd
