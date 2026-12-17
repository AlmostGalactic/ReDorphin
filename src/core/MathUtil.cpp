#include "core/MathUtil.h"

#include <cmath>

namespace rd {

Quat slerp(Quat a, Quat b, float t)
{
    if (a.Dot(b) < 0.0f)
        b = -b;
    return a.SLERP(b, t).Normalized();
}

Quat rotationBetween(Vec3 from, Vec3 to)
{
    from = from.NormalizedOr(Vec3::sAxisY());
    to = to.NormalizedOr(Vec3::sAxisY());
    float d = from.Dot(to);
    if (d > 0.999999f)
        return Quat::sIdentity();
    if (d < -0.999999f) {
        Vec3 axis = from.Cross(Vec3::sAxisX());
        if (axis.LengthSq() < 1e-6f)
            axis = from.Cross(Vec3::sAxisZ());
        return Quat::sRotation(axis.Normalized(), kPi);
    }
    Vec3 c = from.Cross(to);
    return Quat(c.GetX(), c.GetY(), c.GetZ(), 1.0f + d).Normalized();
}

Vec3 toRotationVector(Quat q)
{
    if (q.GetW() < 0.0f)
        q = -q;
    Vec3 axis;
    float angle;
    q.GetAxisAngle(axis, angle);
    if (angle > kPi)
        angle -= 2.0f * kPi;
    return axis * angle;
}

Quat fromRotationVector(Vec3 v)
{
    float angle = v.Length();
    if (angle < 1e-7f)
        return Quat::sIdentity();
    return Quat::sRotation(v / angle, angle);
}

Quat yawOnly(Quat q)
{
    Vec3 fwd = q * Vec3::sAxisZ();
    float yaw = std::atan2(fwd.GetX(), fwd.GetZ());
    return Quat::sRotation(Vec3::sAxisY(), yaw);
}

Vec3 horizontal(Vec3 v)
{
    return Vec3(v.GetX(), 0.0f, v.GetZ());
}

void SmoothNoise::seed(uint64_t s)
{
    Rng rng(s * 2654435761ull + 1);
    for (float &v : mValues)
        v = rng.signedUniform();
}

float SmoothNoise::sample(float t) const
{
    float ft = std::floor(t);
    int i = int(ft);
    float f = t - ft;
    float a = mValues[i & 63];
    float b = mValues[(i + 1) & 63];
    return lerp(a, b, smoothstep(f));
}

} // namespace rd
