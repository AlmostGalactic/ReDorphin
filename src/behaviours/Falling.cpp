#include "behaviours/Falling.h"

#include "behaviours/Motor.h"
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

bool isFalling(const SimCharacter &ch)
{
    float tilt = trunkTilt(ch);
    float vy = ch.centreOfMassVelocity().GetY();
    float h = ch.centreOfMass().GetY();
    return tilt > 0.55f || (tilt > 0.3f && vy < -0.6f) || (vy < -1.5f && h > 0.4f);
}

float predictGround(const SimCharacter &ch, const ParamValues &p, float fallback)
{
    if (p.numbers.count("Predict ground height") && !p.flag("Predict ground height"))
        return p.get("Ground height");
    float best = -1e9f;
    for (int i = 0; i < kNumParts; ++i) {
        const ContactState &c = ch.contact(Part(i));
        if (c.touchingEnvironment)
            best = std::max(best, c.supportHeight);
    }
    return best > -1e8f ? best : fallback;
}

void CatchFallArms::drive(BehaviourContext &ctx, Muscles &m, Vec3 fallDir)
{
    SimCharacter &ch = ctx.ch;
    mElapsed += ctx.dt;
    if (fallDir.LengthSq() < 1e-4f)
        fallDir = ch.forward();
    Vec3 side = Vec3::sAxisY().Cross(fallDir).Normalized(); // left of the fall direction
    Vec3 shoulders = (ch.pivot(Part::LeftUpperArm) + ch.pivot(Part::RightUpperArm)) * 0.5f;

    bool handsDown = ch.contact(Part::LeftHand).touchingEnvironment || ch.contact(Part::RightHand).touchingEnvironment;
    if (handsDown && mImpactTime < 0)
        mImpactTime = mElapsed;
    // Once the hands are down the arms soak up the landing and then let go, instead of reaching on
    // underneath the body that has landed on them.
    float give = mImpactTime < 0 ? 0.0f : clamp01((mElapsed - mImpactTime) / 0.5f);

    float reachT = smoothstep(mElapsed / (speedToSeconds(armsSpeed) * 0.6f));
    // A protective reach is braced hard, then gives once the hands are down.
    float k = muscle(armsStrength) * 1.8f * (1.0f - give);
    bool backwards = fallDir.Dot(ch.forward()) < -0.3f;
    for (Side s : {Side::Left, Side::Right}) {
        Limb l = armOf(s);
        float sign = s == Side::Left ? 1.0f : -1.0f;
        // Which side of the fall line this arm is on depends on which way the chest faces.
        float facing = ch.forward().Dot(fallDir) >= -0.3f ? 1.0f : -1.0f;
        Vec3 lateral = side * sign * facing * (0.12f + 0.35f * armsApart);
        Vec3 target = shoulders + fallDir * (backwards ? 0.25f : 0.38f) + lateral;
        target = Vec3(target.GetX(), std::max(groundHeight + 0.06f, shoulders.GetY() - 0.65f), target.GetZ());
        Vec3 pole = -fallDir + Vec3(0, 0.4f, 0) + lateral * 2.0f;
        TwoBoneResult ik = armTo(ch, s, target, pole, 0.97f);
        if (give >= 1.0f)
            continue;
        const Pose &now = ch.currentPose();
        Quat start = now.local[idx(l.upper)];
        Quat wrist = Quat::sRotation(Vec3::sAxisZ(), sign * 0.7f);
        Quat upper = slerp(slerp(start, ik.upperLocal, reachT), start, give);
        Quat lower = slerp(ik.lowerLocal, now.local[idx(l.lower)], give);
        m.drive(l.upper, upper, k);
        m.drive(l.lower, lower, k * 0.9f);
        m.drive(l.end, s == Side::Left ? wrist : mirrorQuat(Quat::sRotation(Vec3::sAxisZ(), 0.7f)), k * 0.4f);
        m.drive(l.shoulderOrHip, Quat::sIdentity(), k * 0.5f);
    }
    // Keep the face off the floor: look up when going forwards, tuck the chin going backwards.
    float neck = backwards ? 0.45f : -0.35f;
    m.drive(Part::Neck, Quat::sRotation(Vec3::sAxisX(), neck * 0.5f), 0.6f);
    m.drive(Part::Head, Quat::sRotation(Vec3::sAxisX(), neck * 0.5f), 0.6f);
}

namespace {

class CatchFall : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        if (!mTriggered) {
            if (!isFalling(ch))
                return;
            mTriggered = true;
            mDir = fallDirection(ch);
        }
        Vec3 d = fallDirection(ch);
        if (d.LengthSq() > 0.5f && ch.centreOfMass().GetY() > 0.45f)
            mDir = d;
        mArms.armsApart = ctx.p.get("Arms apart");
        mArms.armsSpeed = ctx.p.get("Arms speed");
        mArms.armsStrength = ctx.p.get("Arms strength");
        mArms.groundHeight = predictGround(ch, ctx.p);
        mArms.drive(ctx, m, mDir);
        for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
            m.hold(p, Quat::sIdentity(), 0.35f);
        for (int i = 0; i < kNumParts; ++i)
            if (isLeg(Part(i)))
                m.hold(Part(i), relaxedStandingPose().local[i], 0.25f);
    }

private:
    bool mTriggered = false;
    Vec3 mDir = Vec3::sZero();
    CatchFallArms mArms;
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
        if (!mTriggered) {
            Vec3 d = fallDirection(ch);
            if (!isFalling(ch) || d.Dot(ch.forward()) > -0.3f)
                return;
            mTriggered = true;
            mStart = ctx.time;
            Vec3 lateral = horizontal(ch.centreOfMassVelocity());
            float side = lateral.Dot(ch.rotation(Part::Pelvis) * Vec3::sAxisX());
            mSign = side >= 0 ? 1.0f : -1.0f;
        }
        float t = ctx.time - mStart;
        float urgency = p.get("Twist urgency");
        float twist = smoothstep(t / lerp(0.9f, 0.2f, urgency));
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
            mArms.armsApart = p.get("Arms apart");
            mArms.armsSpeed = p.get("Arms speed");
            mArms.armsStrength = p.get("Arms strength");
            mArms.groundHeight = predictGround(ch, p);
            Vec3 chestFwd = horizontal(ch.rotation(Part::UpperSpine) * Vec3::sAxisZ()).NormalizedOr(ch.forward());
            Vec3 d = fallDirection(ch);
            // Once twisted, reach out the way the chest now faces, towards the ground.
            Vec3 dir = (chestFwd * twist + d * (1.0f - twist)).NormalizedOr(chestFwd);
            if (twist > 0.3f)
                mArms.drive(ctx, m, dir);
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

    bool mTriggered = false;
    float mStart = 0.0f;
    float mSign = 1.0f;
    bool mHavePose = false;
    Pose mPose;
    CatchFallArms mArms;
};

std::vector<ParamDef> groundParams()
{
    return {pBool("Predict ground height", true, "Use the surface the character stands on as the ground."),
            pFloat("Ground height", -100, 100, 0.0f), pFloat("Ground Size", -100, 100, 0.8f)};
}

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
}

} // namespace rd
