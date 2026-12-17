#include "behaviours/Motor.h"

#include <cmath>

namespace rd::control {

Vec3 attached(const SimCharacter &ch, Part frame, Vec3 restPoint)
{
    return ch.pointOn(frame, restPoint);
}

Quat localFor(Quat parentWorld, Quat worldRot)
{
    return (parentWorld.Conjugated() * worldRot).Normalized();
}

Quat localFor(const SimCharacter &ch, Part p, Quat worldRot)
{
    int parent = ch.def().part(p).parent;
    if (parent < 0)
        return worldRot;
    return localFor(ch.rotation(Part(parent)), worldRot);
}

TwoBoneResult armTo(const SimCharacter &ch, Side s, Vec3 wristTarget, Vec3 pole, float reach)
{
    Limb l = armOf(s);
    return solveTwoBone(ch.def(), l, ch.rotation(l.shoulderOrHip), ch.pivot(l.upper), wristTarget, pole, reach);
}

TwoBoneResult legTo(const SimCharacter &ch, Side s, Vec3 ankleTarget, Vec3 pole, float reach)
{
    Limb l = legOf(s);
    return solveTwoBone(ch.def(), l, ch.rotation(Part::Pelvis), ch.pivot(l.upper), ankleTarget, pole, reach);
}

Vec3 restSoleCentre(const CharacterDef &def, Side s)
{
    const PartDef &foot = def.part(s == Side::Left ? Part::LeftFoot : Part::RightFoot);
    const ShapeDef &box = foot.shapes.front();
    return foot.pivot + box.a - Vec3(0, box.halfExtent.GetY(), 0);
}

Vec3 soleCentre(const SimCharacter &ch, Side s)
{
    return ch.pointOn(s == Side::Left ? Part::LeftFoot : Part::RightFoot, restSoleCentre(ch.def(), s));
}

Vec3 trunkAxis(const SimCharacter &ch)
{
    return (ch.pivot(Part::Neck) - ch.pivot(Part::Pelvis)).NormalizedOr(Vec3::sAxisY());
}

float trunkTilt(const SimCharacter &ch)
{
    return std::acos(std::clamp(trunkAxis(ch).GetY(), -1.0f, 1.0f));
}

bool airborne(const SimCharacter &ch)
{
    return ch.contactsWithEnvironment() == 0;
}

float speedToSeconds(float speed)
{
    return lerp(1.6f, 0.12f, clamp01(speed));
}

void JointNoise::seed(uint32_t s)
{
    for (int i = 0; i < 3; ++i)
        mNoise[i].seed(uint64_t(s) * 3 + uint64_t(i));
}

Quat JointNoise::sample(int joint, float time, float amplitude) const
{
    if (amplitude <= 0.0f)
        return Quat::sIdentity();
    float t = time * 2.5f + float(joint) * 7.31f;
    Vec3 v(mNoise[0].sample(t), mNoise[1].sample(t + 13.7f), mNoise[2].sample(t + 29.1f));
    return fromRotationVector(v * amplitude);
}

} // namespace rd::control
