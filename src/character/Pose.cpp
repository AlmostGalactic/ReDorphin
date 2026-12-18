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

    // The elbow or knee can swivel about the line to the target. The pole asks for one swivel,
    // but each swivel also turns the upper bone about its own length, and a shoulder or hip only
    // turns so far: past it the joint would be wrenched against its limit. So the swivel is the
    // one nearest the pole that the joint can actually take, and with no clear pole, the one
    // nearest the middle of the joint's range.
    Vec3 v = (u0 + lowerLocal * l0).Normalized();
    Quat parentInv = parentWorld.Conjugated();
    const JointDef &j = upper.joint;
    auto excessOf = [&](Quat local) {
        Vec3 l = limitAngles(j, local);
        auto over = [](float x, float lo, float hi) { return x < lo ? lo - x : (x > hi ? x - hi : 0.0f); };
        return over(l.GetX(), j.twistMin, j.twistMax) + over(l.GetY(), j.swingYMin, j.swingYMax) +
               over(l.GetZ(), j.swingZMin, j.swingZMax);
    };
    struct Aim {
        Quat local;
        float excess;
    };
    auto aim = [&](Vec3 dir) {
        Quat align = rotationBetween(v, dir);
        Vec3 mid = align * u0;
        Vec3 midPerp = mid - dir * mid.Dot(dir);
        Vec3 polePerp = pole - dir * pole.Dot(dir);
        float poleAng = 0.0f, poleWeight = 0.0f;
        if (midPerp.LengthSq() > 1e-8f && polePerp.LengthSq() > 1e-8f) {
            poleWeight = std::min(1.0f, polePerp.Length() / std::max(pole.Length(), 1e-6f) * 2.0f);
            midPerp = midPerp.Normalized();
            polePerp = polePerp.Normalized();
            poleAng = std::atan2(midPerp.Cross(polePerp).Dot(dir), midPerp.Dot(polePerp));
        }
        auto localAt = [&](float ang) { return (parentInv * Quat::sRotation(dir, ang) * align).Normalized(); };
        auto costAt = [&](float ang) {
            Quat q = localAt(ang);
            float centred = std::fabs(limitAngles(j, q).GetX() - 0.5f * (j.twistMin + j.twistMax));
            return 4.0f * excessOf(q) + poleWeight * (1.0f - std::cos(ang - poleAng)) +
                   0.05f * (1.0f - poleWeight) * centred;
        };
        constexpr int kTries = 36;
        float best = poleAng, bestCost = costAt(poleAng);
        for (int i = 1; i < kTries; ++i) {
            float ang = poleAng + (2.0f * kPi * i) / kTries;
            float c = costAt(ang);
            if (c < bestCost) {
                bestCost = c;
                best = ang;
            }
        }
        for (float step = kPi / kTries; step > 0.004f; step *= 0.5f) {
            for (float ang : {best - step, best + step}) {
                float c = costAt(ang);
                if (c < bestCost) {
                    bestCost = c;
                    best = ang;
                }
            }
        }
        Quat q = localAt(best);
        return Aim{q, excessOf(q)};
    };

    // A target the limb cannot point at, such as one behind the back, is reached for as far as
    // the joint goes, turning from the middle of its range towards the target, instead of being
    // forced past the limit.
    constexpr float kSlack = 0.02f;
    Aim out = aim(tDir);
    if (out.excess > kSlack) {
        Vec3 home = (parentWorld * j.parentFrameOffset * v).Normalized();
        Aim ok = aim(home);
        float lo = 0.0f, hi = 1.0f;
        for (int i = 0; i < 10 && ok.excess <= kSlack; ++i) {
            float t = 0.5f * (lo + hi);
            Aim a = aim(slerp(rotationBetween(home, tDir), Quat::sIdentity(), 1.0f - t) * home);
            if (a.excess <= kSlack) {
                lo = t;
                ok = a;
            } else {
                hi = t;
            }
        }
        if (ok.excess < out.excess) {
            out = ok;
            reached = false;
        }
    }
    return {out.local, lowerLocal, reached};
}

Vec3 limitAngles(const JointDef &j, Quat local)
{
    Vec3 x = j.twistAxis.Normalized();
    Vec3 z = x.Cross(j.planeAxis).Normalized();
    Vec3 y = z.Cross(x);
    Quat frame = Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), Vec4(0, 0, 0, 1)).GetQuaternion();
    Quat q = (frame.Conjugated() * j.parentFrameOffset.Conjugated() * local * frame).Normalized();
    if (q.GetW() < 0)
        q = -q;
    float twist = 2.0f * std::atan2(q.GetX(), q.GetW());
    Quat swing = q * Quat::sRotation(Vec3::sAxisX(), twist).Conjugated();
    if (swing.GetW() < 0)
        swing = -swing;
    return Vec3(twist, 2.0f * std::atan2(swing.GetY(), swing.GetW()), 2.0f * std::atan2(swing.GetZ(), swing.GetW()));
}

} // namespace rd
