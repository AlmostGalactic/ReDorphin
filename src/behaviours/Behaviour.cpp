#include "behaviours/Behaviour.h"

namespace rd {

PartMask maskOf(std::initializer_list<Part> parts)
{
    PartMask m = 0;
    for (Part p : parts)
        m |= bit(p);
    return m;
}

PartMask armMask(Side s)
{
    Limb l = armOf(s);
    return maskOf({l.shoulderOrHip, l.upper, l.lower, l.end});
}

PartMask legMask(Side s)
{
    Limb l = legOf(s);
    return maskOf({l.upper, l.lower, l.end});
}

PartMask armsMask()
{
    return armMask(Side::Left) | armMask(Side::Right);
}

PartMask legsMask()
{
    return legMask(Side::Left) | legMask(Side::Right);
}

PartMask spineMask()
{
    return maskOf({Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine, Part::Neck, Part::Head});
}

void Muscles::write(Part p, Quat target, float stiffness, float damping, int level)
{
    if (!owns(p) || p == Part::Pelvis)
        return;
    JointDrive &d = mCh.drives()[idx(p)];
    if (d.level > level)
        return;
    d.target = target.Normalized();
    d.stiffness = stiffness;
    d.damping = damping;
    d.level = level;
    mWritten |= bit(p);
}

void Muscles::drive(Part p, Quat target, float stiffness, float damping)
{
    write(p, target, stiffness, damping, 2);
}

void Muscles::hold(Part p, Quat target, float stiffness, float damping)
{
    write(p, target, stiffness, damping, 1);
}

void Muscles::drivePose(const Pose &pose, PartMask parts, float stiffness, float damping)
{
    for (int i = 1; i < kNumParts; ++i)
        if (parts & (1u << i))
            drive(Part(i), pose.local[i], stiffness, damping);
}

void Muscles::holdPose(const Pose &pose, PartMask parts, float stiffness, float damping)
{
    for (int i = 1; i < kNumParts; ++i)
        if (parts & (1u << i))
            hold(Part(i), pose.local[i], stiffness, damping);
}

void Muscles::blendOver(const std::array<JointDrive, kNumParts> &below, PartMask parts, float weight)
{
    if (weight >= 1.0f)
        return;
    for (int j = 1; j < kNumParts; ++j) {
        if (!(mWritten & parts & (1u << j)))
            continue;
        JointDrive &d = mCh.drives()[j];
        const JointDrive &b = below[j];
        d.target = slerp(b.target, d.target, weight);
        d.stiffness = lerp(b.stiffness, d.stiffness, weight);
        d.damping = lerp(b.damping, d.damping, weight);
    }
}

void Muscles::relax(Part p, float damping)
{
    write(p, Quat::sIdentity(), 0.0f, damping, 2);
}

const char *categoryName(BehaviourCategory c)
{
    switch (c) {
    case BehaviourCategory::HandsAndArms:
        return "Hand and arm behaviours";
    case BehaviourCategory::Legs:
        return "Leg behaviours";
    case BehaviourCategory::WholeBody:
        return "Whole body behaviours";
    case BehaviourCategory::PhysicalEffect:
        return "Physical effect behaviours";
    }
    return "";
}

} // namespace rd
