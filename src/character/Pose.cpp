#include "character/Pose.h"

#include "character/StandardCharacter.h"
#include "core/MathUtil.h"

#include <cmath>

namespace rd {

WorldPose forwardKinematics(const CharacterDef &def, const Pose &pose)
{
    WorldPose w;
    for (int i = 0; i < kNumParts; ++i) {
        const PartDef &p = def.parts[i];
        if (p.parent < 0) {
            w.rot[i] = pose.local[i];
            w.pos[i] = pose.rootPos;
            continue;
        }
        const PartDef &parent = def.parts[p.parent];
        w.rot[i] = (w.rot[p.parent] * pose.local[i]).Normalized();
        w.pos[i] = w.pos[p.parent] + w.rot[p.parent] * (p.pivot - parent.pivot);
    }
    return w;
}

Pose localPose(const CharacterDef &def, const WorldPose &world)
{
    Pose pose;
    for (int i = 0; i < kNumParts; ++i) {
        int parent = def.parts[i].parent;
        pose.local[i] = parent < 0 ? world.rot[i] : (world.rot[parent].Conjugated() * world.rot[i]).Normalized();
    }
    pose.rootPos = world.pos[0];
    return pose;
}

Pose restPose()
{
    return Pose();
}

Pose relaxedStandingPose()
{
    Pose p;
    auto set = [&](Part part, Vec3 axis, float angle) { p.local[idx(part)] = Quat::sRotation(axis, angle); };
    const Vec3 X = Vec3::sAxisX();
    set(Part::LeftLowerLeg, X, 0.08f);
    set(Part::RightLowerLeg, X, 0.08f);
    set(Part::LeftUpperLeg, X, -0.05f);
    set(Part::RightUpperLeg, X, -0.05f);
    set(Part::LeftFoot, X, -0.03f);
    set(Part::RightFoot, X, -0.03f);
    set(Part::LeftForearm, -X, 0.25f);
    set(Part::RightForearm, -X, 0.25f);
    set(Part::LeftUpperArm, X, -0.05f);
    set(Part::RightUpperArm, X, -0.05f);
    return p;
}

// Where each joint comes to rest with its muscles slack: the resting (loose-packed) positions of
// clinical anatomy. Hip 30 degrees flexed, 30 abducted and turned out a little; knee 25 flexed;
// ankle 10 pointed; shoulder 55 abducted and 30 forward; elbow 70 flexed; spine and neck midway.
// `vary` scales the angles so the two sides of a body never settle as mirror images.
namespace {

Quat restingJoint(Part p, float vary)
{
    const Vec3 X = Vec3::sAxisX(), Y = Vec3::sAxisY(), Z = Vec3::sAxisZ();
    auto deg = [&](float d) { return d * kPi / 180.0f * vary; };
    float side = 1.0f;
    switch (p) {
    case Part::RightUpperLeg:
    case Part::RightLowerLeg:
    case Part::RightFoot:
    case Part::RightUpperArm:
    case Part::RightForearm:
    case Part::RightHand:
        side = -1.0f;
        break;
    default:
        break;
    }
    switch (p) {
    case Part::LeftUpperLeg:
    case Part::RightUpperLeg:
        return Quat::sRotation(Z, side * deg(30)) * Quat::sRotation(X, -deg(30)) * Quat::sRotation(Y, side * deg(20));
    case Part::LeftLowerLeg:
    case Part::RightLowerLeg:
        return Quat::sRotation(X, deg(25));
    case Part::LeftFoot:
    case Part::RightFoot:
        return Quat::sRotation(X, deg(10));
    case Part::LeftUpperArm:
    case Part::RightUpperArm:
        return Quat::sRotation(Y, -side * deg(30)) * Quat::sRotation(Z, side * deg(55));
    case Part::LeftForearm:
    case Part::RightForearm:
        return Quat::sRotation(-X, deg(70));
    case Part::LeftHand:
    case Part::RightHand:
        return Quat::sRotation(X, -deg(10));
    case Part::LowerSpine:
    case Part::MiddleSpine:
    case Part::UpperSpine:
        return Quat::sRotation(X, deg(4));
    case Part::Neck:
    case Part::Head:
        return Quat::sRotation(X, deg(8));
    default:
        return Quat::sIdentity();
    }
}

} // namespace

Pose restingPose(uint32_t seed)
{
    Rng r(uint64_t(seed) * 0xD1B54A32D192ED03ull + 7);
    Pose p;
    for (int i = 0; i < kNumParts; ++i)
        p.local[i] = restingJoint(Part(i), seed ? 0.7f + 0.6f * r.uniform() : 1.0f);
    return p;
}

Pose blendPoses(const Pose &a, const Pose &b, float t)
{
    Pose out;
    for (int i = 0; i < kNumParts; ++i)
        out.local[i] = slerp(a.local[i], b.local[i], t);
    out.rootPos = a.rootPos + (b.rootPos - a.rootPos) * t;
    return out;
}

TwoBoneResult solveTwoBone(const CharacterDef &def, Limb limb, Quat parentWorld, Vec3 rootPivot, Vec3 target,
                           Vec3 pole, float reach)
{
    const PartDef &upper = def.part(limb.upper);
    const PartDef &lower = def.part(limb.lower);
    const PartDef &end = def.part(limb.end);

    // Rest-space bone vectors. Because bodies are identity-rotated at rest, a local rotation is
    // directly a rotation of these vectors.
    Vec3 u0 = lower.pivot - upper.pivot;
    Vec3 l0 = end.pivot - lower.pivot;
    float a = u0.Length();
    float b = l0.Length();

    Vec3 toTarget = target - rootPivot;
    float d = toTarget.Length();
    float maxD = (a + b) * std::clamp(reach, 0.1f, 1.0f);
    float minD = std::fabs(a - b) + 0.02f;
    bool reached = d <= maxD && d >= minD;
    d = std::clamp(d, minD, maxD);
    Vec3 tDir = toTarget.NormalizedOr(parentWorld * Vec3(0, -1, 0));

    // Hinge axis of the middle joint in rest space; the IK bends about it.
    Vec3 h = lower.joint.twistAxis;
    Vec3 lPar = h * l0.Dot(h);
    Vec3 lPerp = l0 - lPar;
    float A = u0.Dot(lPerp);
    float B = u0.Dot(h.Cross(lPerp));
    float C = (d * d - a * a - b * b) * 0.5f - u0.Dot(lPar);
    float R = std::sqrt(A * A + B * B);
    float base = std::atan2(B, A);
    float delta = std::acos(std::clamp(C / std::max(R, 1e-6f), -1.0f, 1.0f));
    float c1 = base + delta;
    float c2 = base - delta;
    auto wrap = [](float x) {
        while (x > kPi)
            x -= 2 * kPi;
        while (x < -kPi)
            x += 2 * kPi;
        return x;
    };
    c1 = wrap(c1);
    c2 = wrap(c2);
    float lo = lower.joint.twistMin, hi = lower.joint.twistMax;
    auto cost = [&](float x) { return x < lo ? lo - x : (x > hi ? x - hi : 0.0f); };
    float beta = cost(c1) <= cost(c2) ? c1 : c2;
    beta = std::clamp(beta, lo, hi);
    Quat lowerLocal = Quat::sRotation(h, beta);

    Vec3 v = u0 + lowerLocal * l0;
    Quat align = rotationBetween(v.Normalized(), tDir);

    Vec3 mid = align * u0;
    Vec3 midPerp = mid - tDir * mid.Dot(tDir);
    Vec3 polePerp = pole - tDir * pole.Dot(tDir);
    Quat swivel = Quat::sIdentity();
    if (midPerp.LengthSq() > 1e-8f && polePerp.LengthSq() > 1e-8f) {
        midPerp = midPerp.Normalized();
        polePerp = polePerp.Normalized();
        float ang = std::atan2(midPerp.Cross(polePerp).Dot(tDir), midPerp.Dot(polePerp));
        swivel = Quat::sRotation(tDir, ang);
    }
    Quat upperWorld = (swivel * align).Normalized();
    return {(parentWorld.Conjugated() * upperWorld).Normalized(), lowerLocal, reached};
}

} // namespace rd
