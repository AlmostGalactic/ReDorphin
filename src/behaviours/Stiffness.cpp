#include "behaviours/Motor.h"
#include "behaviours/Registry.h"

namespace rd {

namespace {

using namespace control;

const PartMask kHeadNeck = maskOf({Part::Neck, Part::Head});
const PartMask kTorso = maskOf({Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine});

// Holds the shape the body had when the event started, region by region.
class BodyStiffness : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const Pose &p = mTween.start();
        m.drivePose(p, kHeadNeck, ctx.p.get("Head and neck stiffness"));
        m.drivePose(p, kTorso, ctx.p.get("Torso stiffness"));
        m.drivePose(p, armMask(Side::Left), ctx.p.get("Left arm stiffness"));
        m.drivePose(p, armMask(Side::Right), ctx.p.get("Right arm stiffness"));
        m.drivePose(p, legMask(Side::Left), ctx.p.get("Left leg stiffness"));
        m.drivePose(p, legMask(Side::Right), ctx.p.get("Right leg stiffness"));
    }

private:
    Tween mTween;
};

class WholeBodyStiffness : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        m.drivePose(mTween.start(), kAllParts, ctx.p.get("Stiffness"));
    }

private:
    Tween mTween;
};

Pose foetalPose()
{
    Pose p;
    const Vec3 X = Vec3::sAxisX();
    auto set = [&](Part part, Quat q) { p.local[idx(part)] = q; };
    set(Part::LowerSpine, Quat::sRotation(X, 0.45f));
    set(Part::MiddleSpine, Quat::sRotation(X, 0.35f));
    set(Part::UpperSpine, Quat::sRotation(X, 0.25f));
    set(Part::Neck, Quat::sRotation(X, 0.45f));
    set(Part::Head, Quat::sRotation(X, 0.30f));

    Quat hip = Quat::sRotation(X, -1.9f) * Quat::sRotation(Vec3::sAxisZ(), 0.1f);
    set(Part::LeftUpperLeg, hip);
    set(Part::RightUpperLeg, mirrorQuat(hip));
    set(Part::LeftLowerLeg, Quat::sRotation(X, 2.2f));
    set(Part::RightLowerLeg, Quat::sRotation(X, 2.2f));
    set(Part::LeftFoot, Quat::sRotation(X, 0.4f));
    set(Part::RightFoot, Quat::sRotation(X, 0.4f));

    Quat clav = Quat::sRotation(Vec3::sAxisY(), -0.25f);
    set(Part::LeftShoulder, clav);
    set(Part::RightShoulder, mirrorQuat(clav));
    Quat shoulder = Quat::sRotation(Vec3::sAxisZ(), -0.25f) * Quat::sRotation(X, -1.2f);
    set(Part::LeftUpperArm, shoulder);
    set(Part::RightUpperArm, mirrorQuat(shoulder));
    set(Part::LeftForearm, Quat::sRotation(-X, 2.2f));
    set(Part::RightForearm, Quat::sRotation(-X, 2.2f));
    set(Part::LeftHand, Quat::sRotation(Vec3::sAxisZ(), -0.4f));
    set(Part::RightHand, mirrorQuat(Quat::sRotation(Vec3::sAxisZ(), -0.4f)));
    return p;
}

class BodyFoetal : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        static const Pose goal = foetalPose();
        const ParamValues &p = ctx.p;
        float armT = smoothstep(ctx.time / speedToSeconds(p.get("Arms speed")));
        float legT = smoothstep(ctx.time / speedToSeconds(p.get("Legs speed")));
        for (int i = 1; i < kNumParts; ++i) {
            Part part = Part(i);
            Quat g = goal.local[i];
            if (isArm(part))
                m.drive(part, mTween.at(part, g, armT), muscle(p.get("Arms strength")));
            else if (isLeg(part))
                m.drive(part, mTween.at(part, g, legT), muscle(p.get("Legs strength")));
            else
                m.drive(part, mTween.at(part, g, legT), p.get("Torso stiffness"));
        }
    }

private:
    Tween mTween;
};

class LegsStraighten : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        for (Side s : {Side::Left, Side::Right}) {
            const char *on = s == Side::Left ? "Straighten left leg" : "Straighten right leg";
            const char *speed = s == Side::Left ? "Left leg speed" : "Right leg speed";
            const char *strength = s == Side::Left ? "Left leg strength" : "Right leg strength";
            if (!p.flag(on))
                continue;
            Limb l = legOf(s);
            float t = smoothstep(ctx.time / speedToSeconds(p.get(speed)));
            float k = muscle(p.get(strength));
            m.drive(l.lower, mTween.at(l.lower, Quat::sIdentity(), t), k);
            m.drive(l.end, mTween.at(l.end, Quat::sIdentity(), t), k * 0.7f);
            m.hold(l.upper, mTween.start().local[idx(l.upper)], k * 0.6f);
        }
        m.holdPose(mTween.start(), armsMask() | spineMask(), p.get("Arm and torso stiffness"));
    }

private:
    Tween mTween;
};

} // namespace

void reg::stiffness(std::vector<BehaviourInfo> &out)
{
    out.push_back({"Body Stiffness",
                   BehaviourCategory::WholeBody,
                   false,
                   "Stiffens or relaxes individual body regions, holding the shape they had at the start.",
                   {pFloat("Head and neck stiffness", 0, 1, 0.6f), pFloat("Torso stiffness", 0, 1, 0.6f),
                    pFloat("Left arm stiffness", 0, 1, 0.6f), pFloat("Right arm stiffness", 0, 1, 0.6f),
                    pFloat("Left leg stiffness", 0, 1, 0.6f), pFloat("Right leg stiffness", 0, 1, 0.6f)},
                   make<BodyStiffness>()});
    out.push_back({"Whole Body Stiffness",
                   BehaviourCategory::WholeBody,
                   false,
                   "Stiffens or relaxes the entire body.",
                   {pFloat("Stiffness", 0, 1, 0.6f)},
                   make<WholeBodyStiffness>()});
    out.push_back({"Body Foetal",
                   BehaviourCategory::WholeBody,
                   false,
                   "Curls into a ball, pulling arms and legs in towards the torso.",
                   {pFloat("Torso stiffness", 0, 1, 0.5f), pFloat("Arms speed", 0, 1, 0.5f),
                    pFloat("Arms strength", 0, 1, 0.5f), pFloat("Legs speed", 0, 1, 0.7f),
                    pFloat("Legs strength", 0, 1, 0.5f)},
                   make<BodyFoetal>()});
    out.push_back({"Legs Straighten",
                   BehaviourCategory::Legs,
                   false,
                   "Straightens the legs.",
                   {pBool("Straighten left leg", true), pFloat("Left leg speed", 0, 1, 0.8f),
                    pFloat("Left leg strength", 0, 1, 0.6f), pBool("Straighten right leg", true),
                    pFloat("Right leg speed", 0, 1, 0.8f), pFloat("Right leg strength", 0, 1, 0.6f),
                    pFloat("Arm and torso stiffness", 0, 1, 0.3f)},
                   make<LegsStraighten>()});
}

} // namespace rd
