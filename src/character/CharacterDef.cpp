#include "character/CharacterDef.h"

namespace rd {

namespace {
const char *kPartNames[kNumParts] = {
    "PelvisMass",       "LowerSpineMass",    "MiddleSpineMass",   "UpperSpineMass",   "NeckMass",
    "HeadMass",         "LeftShoulderMass",  "LeftUpperArmMass",  "LeftForearmMass",  "LeftHandMass",
    "RightShoulderMass", "RightUpperArmMass", "RightForearmMass", "RightHandMass",    "LeftUpperLegMass",
    "LeftLowerLegMass", "LeftFootMass",      "RightUpperLegMass", "RightLowerLegMass", "RightFootMass",
};
}

const char *partName(Part p)
{
    return kPartNames[idx(p)];
}

bool partFromName(const std::string &name, Part &out)
{
    for (int i = 0; i < kNumParts; ++i) {
        if (name == kPartNames[i]) {
            out = Part(i);
            return true;
        }
    }
    return false;
}

Limb armOf(Side s)
{
    if (s == Side::Left)
        return {Part::LeftShoulder, Part::LeftUpperArm, Part::LeftForearm, Part::LeftHand};
    return {Part::RightShoulder, Part::RightUpperArm, Part::RightForearm, Part::RightHand};
}

Limb legOf(Side s)
{
    if (s == Side::Left)
        return {Part::Pelvis, Part::LeftUpperLeg, Part::LeftLowerLeg, Part::LeftFoot};
    return {Part::Pelvis, Part::RightUpperLeg, Part::RightLowerLeg, Part::RightFoot};
}

Side sideOf(Part p)
{
    switch (p) {
    case Part::RightShoulder:
    case Part::RightUpperArm:
    case Part::RightForearm:
    case Part::RightHand:
    case Part::RightUpperLeg:
    case Part::RightLowerLeg:
    case Part::RightFoot:
        return Side::Right;
    default:
        return Side::Left;
    }
}

bool isArm(Part p)
{
    return p >= Part::LeftShoulder && p <= Part::RightHand;
}

bool isLeg(Part p)
{
    return p >= Part::LeftUpperLeg && p <= Part::RightFoot;
}

bool isSpineOrHead(Part p)
{
    return p >= Part::LowerSpine && p <= Part::Head;
}

Part mirrorPart(Part p)
{
    if (p >= Part::LeftShoulder && p <= Part::LeftHand)
        return Part(idx(p) + 4);
    if (p >= Part::RightShoulder && p <= Part::RightHand)
        return Part(idx(p) - 4);
    if (p >= Part::LeftUpperLeg && p <= Part::LeftFoot)
        return Part(idx(p) + 3);
    if (p >= Part::RightUpperLeg && p <= Part::RightFoot)
        return Part(idx(p) - 3);
    return p;
}

float CharacterDef::totalMass() const
{
    float m = 0;
    for (const PartDef &p : parts)
        m += p.mass;
    return m;
}

Vec3 CharacterDef::endEffectorRest(Part p) const
{
    const PartDef &d = part(p);
    const ShapeDef &s = d.shapes.front();
    if (s.type == ShapeType::Capsule)
        return d.pivot + s.b + (s.b - s.a).NormalizedOr(Vec3::sAxisY()) * s.radius;
    return d.pivot + s.a;
}

} // namespace rd
