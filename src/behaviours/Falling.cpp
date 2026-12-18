#include "behaviours/Falling.h"

#include "behaviours/Motor.h"
#include "behaviours/Reflexes.h"
#include "behaviours/Registry.h"

#include <cmath>

namespace rd {

using namespace control;

Vec3 fallDirection(const SimCharacter &ch)
{
    Vec3 v = horizontal(ch.centreOfMassVelocity());
    Vec3 lean = horizontal(trunkAxis(ch));
    Vec3 d = v * 0.6f + lean * 1.5f;
    return d.LengthSq() > 1e-4f ? d.Normalized() : Vec3::sZero();
}

namespace {

// The reflexes already reach for an impact; catching the fall is asking them to do it readily.
class CatchFall : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        if (ctx.reflexes)
            ctx.reflexes->ask({1.0f, ctx.p.get("Arms apart"), ctx.p.get("Arms speed"), ctx.p.get("Arms strength")});
    }
};

enum class TwistArms { CatchFall, CoverFace, Passive };

// Falling backwards, the character rolls the trunk round so it lands facing the ground.
template <TwistArms Arms>
class FallBackTwist : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        // The roll builds up as a backwards fall becomes a threat, and once begun it is seen
        // through.
        float threat = ctx.reflexes ? ctx.reflexes->threat() : 0.0f;
        float backwards = clamp01((-fallDirection(ch).Dot(ch.forward()) - 0.1f) / 0.4f);
        float urgency = p.get("Twist urgency");
        float drive = mTwist > 0.0f ? 1.0f : smoothstep(threat * backwards * 2.0f);
        if (mTwist <= 0.0f && drive > 0.0f) {
            float side = horizontal(ch.centreOfMassVelocity()).Dot(ch.rotation(Part::Pelvis) * Vec3::sAxisX());
            mSign = side >= 0 ? 1.0f : -1.0f;
        }
        mTwist = std::min(1.0f, mTwist + drive * ctx.dt / lerp(0.9f, 0.2f, urgency));
        if (mTwist <= 0.0f)
            return;
        float t = mTwist * lerp(0.9f, 0.2f, urgency);
        float twist = smoothstep(mTwist);
        std::array<JointDrive, kNumParts> below = ch.drives();
        float stiff = Arms == TwistArms::CatchFall ? 0.7f : p.get("Leg and torso stiffness");
        float k = 0.4f + 0.6f * stiff;
        Quat spine = Quat::sRotation(Vec3::sAxisY(), mSign * 0.3f * twist) *
                     Quat::sRotation(Vec3::sAxisZ(), -mSign * 0.15f * twist);
        for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
            m.drive(sp, spine, k);
        m.drive(Part::Neck, Quat::sRotation(Vec3::sAxisY(), mSign * 0.4f * twist), 0.5f);
        // The leg on the turning side swings across to help the roll.
        Side lead = mSign > 0 ? Side::Right : Side::Left;
        Limb l = legOf(lead);
        Quat across = Quat::sRotation(Vec3::sAxisX(), -0.7f * twist) *
                      Quat::sRotation(Vec3::sAxisY(), (lead == Side::Left ? -1.0f : 1.0f) * 0.5f * twist);
        m.drive(l.upper, across, 0.3f + 0.5f * stiff);
        m.drive(l.lower, Quat::sRotation(Vec3::sAxisX(), 0.6f * twist), 0.3f + 0.5f * stiff);
        Limb o = legOf(lead == Side::Left ? Side::Right : Side::Left);
        m.hold(o.upper, Quat::sRotation(Vec3::sAxisX(), -0.2f), 0.4f * stiff);
        m.hold(o.lower, Quat::sRotation(Vec3::sAxisX(), 0.3f), 0.4f * stiff);

        if constexpr (Arms == TwistArms::CatchFall) {
            if (ctx.reflexes)
                ctx.reflexes->ask({1.0f, p.get("Arms apart"), p.get("Arms speed"), p.get("Arms strength")});
        } else if constexpr (Arms == TwistArms::CoverFace) {
            float at = smoothstep(t / speedToSeconds(p.get("Arms speed")));
            float ak = muscle(p.get("Arms strength"));
            for (Side s : {Side::Left, Side::Right}) {
                Limb a = armOf(s);
                bool left = s == Side::Left;
                Vec3 wrist = attached(ch, Part::UpperSpine, Vec3(left ? 0.05f : -0.05f, 1.63f, 0.19f));
                TwoBoneResult ik = armTo(ch, s, wrist, ch.rotation(Part::UpperSpine) * Vec3(left ? 1.0f : -1.0f, -1, 0));
                Quat start = mStartPose(ch).local[idx(a.upper)];
                m.drive(a.upper, slerp(start, ik.upperLocal, at), ak);
                m.drive(a.lower, ik.lowerLocal, ak);
            }
        } else {
            float as = p.get("Arms stiffness");
            for (int i = 0; i < kNumParts; ++i)
                if (isArm(Part(i)))
                    m.drive(Part(i), relaxedStandingPose().local[i], as * 0.6f);
        }
        m.blendOver(below, kAllParts, smoothstep(mTwist * 3.0f));
    }

private:
    const Pose &mStartPose(const SimCharacter &ch)
    {
        if (!mHavePose) {
            mPose = ch.currentPose();
            mHavePose = true;
        }
        return mPose;
    }

    float mTwist = 0.0f;
    float mSign = 1.0f;
    bool mHavePose = false;
    Pose mPose;
};

std::vector<ParamDef> groundParams()
{
    return {pBool("Predict ground height", true, "Use the surface the character stands on as the ground."),
            pFloat("Ground height", -100, 100, 0.0f), pFloat("Ground Size", -100, 100, 0.8f)};
}

class GetUpFromGround : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        if (ctx.reflexes) {
            ReflexGoals g;
            g.recover = ctx.p.get("Effort", 1.0f);
            ctx.reflexes->ask(g);
        }
    }
};

} // namespace

void reg::falling(std::vector<BehaviourInfo> &out)
{
    using C = BehaviourCategory;
    std::vector<ParamDef> catchFall = {pFloat("Arms apart", 0, 1, 0.5f), pFloat("Arms speed", 0, 1, 0.7f),
                                       pFloat("Arms strength", 0, 1, 0.7f)};
    for (auto &d : groundParams())
        catchFall.push_back(d);
    out.push_back({"Catch Fall", C::WholeBody, true,
                   "When falling, puts the arms out to keep the head and upper body off the ground.", catchFall,
                   make<CatchFall>()});
    out.push_back({"Fall Back, Twist And Catch Fall",
                   C::WholeBody,
                   true,
                   "Falling backwards, twists round and catches the fall with the arms.",
                   {pFloat("Twist urgency", 0, 1, 0.3f), pFloat("Arms apart", 0, 1, 0.6f), pFloat("Arms speed", 0, 1, 0.8f),
                    pFloat("Arms strength", 0, 1, 0.8f)},
                   make<FallBackTwist<TwistArms::CatchFall>>()});
    out.push_back({"Fall Back, Twist And Cover Face",
                   C::WholeBody,
                   true,
                   "Falling backwards, twists round and shields the head with the arms.",
                   {pFloat("Twist urgency", 0, 1, 0.5f), pFloat("Arms speed", 0, 1, 0.5f),
                    pFloat("Arms strength", 0, 1, 0.5f), pFloat("Leg and torso stiffness", 0, 1, 0.5f)},
                   make<FallBackTwist<TwistArms::CoverFace>>()});
    out.push_back({"Fall Back, Twist With Passive Arms",
                   C::WholeBody,
                   true,
                   "Falling backwards, twists round, leaving the arms loose.",
                   {pFloat("Twist urgency", 0, 1, 0.5f), pFloat("Arms stiffness", 0, 1, 0.1f),
                    pFloat("Leg and torso stiffness", 0, 1, 0.5f)},
                   make<FallBackTwist<TwistArms::Passive>>()});
    out.push_back({"Get Up From Ground",
                   C::WholeBody,
                   true,
                   "Lying on the ground, rolls onto the front and pushes up onto hands and knees, in heaves.",
                   {pFloat("Effort", 0, 1, 1.0f)},
                   make<GetUpFromGround>()});
}

} // namespace rd
