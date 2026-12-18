#include "behaviours/Motor.h"
#include "behaviours/Reflexes.h"
#include "behaviours/Registry.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <cmath>

namespace rd {

namespace {

using namespace control;

// Where the wrists go, given in rest-pose coordinates of the character (left side, +X) and
// carried by `frame`, plus which way the elbows point.
struct ArmGoal {
    Part frame;
    Vec3 leftWrist;
    Vec3 rightWrist;
    Vec3 leftPole;
    float reach = 0.97f;
    float clavicleLift = 0.0f;
    float wristFlex = 0.0f;
    // For poses where the forearms cross: the arm that ends on top (0 left, 1 right) follows the
    // other a beat later and comes in over it, rather than both meeting in the middle.
    int over = -1;
};

Vec3 mirrorX(Vec3 v)
{
    return Vec3(-v.GetX(), v.GetY(), v.GetZ());
}

// Drives both arms towards an ArmGoal through IK, at the speed and strength of the event.
class ArmPose : public Behaviour {
public:
    explicit ArmPose(ArmGoal goal) : mGoal(goal) {}

    void start(BehaviourContext &ctx) override
    {
        mTween.capture(ctx.ch);
        mNoise.seed(uint32_t(ctx.p.integer("Random number seed")));
    }

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        SimCharacter &ch = ctx.ch;
        float u = ctx.time / speedToSeconds(p.get("Speed", 0.6f));
        float k = muscle(p.get("Strength", 0.5f));
        float noise = p.get("Noise level") * 0.35f;
        Quat frameRot = ch.rotation(mGoal.frame);

        for (Side s : {Side::Left, Side::Right}) {
            Limb l = armOf(s);
            bool left = s == Side::Left;
            bool over = mGoal.over == (left ? 0 : 1);
            float t = mGoal.over < 0 ? smoothstep(u) : over ? smoothstep((u - 0.3f) / 0.9f) : smoothstep(u / 0.85f);
            Vec3 goal = left ? mGoal.leftWrist : mGoal.rightWrist;
            if (over)
                goal += Vec3(0, 0, 0.14f * (1.0f - t));
            Vec3 wrist = attached(ch, mGoal.frame, goal);
            Vec3 pole = frameRot * (left ? mGoal.leftPole : mirrorX(mGoal.leftPole));
            TwoBoneResult ik = armTo(ch, s, wrist, pole, mGoal.reach);

            Quat clav = Quat::sRotation(Vec3::sAxisZ(), mGoal.clavicleLift);
            Quat hand = Quat::sRotation(Vec3::sAxisZ(), -mGoal.wristFlex);
            if (!left) {
                clav = mirrorQuat(clav);
                hand = mirrorQuat(hand);
            }
            Quat n = mNoise.sample(idx(l.upper), ctx.time, noise);
            m.drive(l.shoulderOrHip, mTween.at(l.shoulderOrHip, clav, t), k * 0.8f);
            m.drive(l.upper, mTween.at(l.upper, n * ik.upperLocal, t), k);
            m.drive(l.lower, mTween.at(l.lower, ik.lowerLocal, t), k * 0.9f);
            m.drive(l.end, mTween.at(l.end, hand, t), k * 0.5f);
        }
        m.holdPose(mTween.start(), legsMask() | spineMask(), p.get("Leg and torso stiffness", 0.5f));
    }

private:
    ArmGoal mGoal;
    Tween mTween;
    JointNoise mNoise;
};

template <ArmGoal (*Goal)()>
class FixedArmPose : public ArmPose {
public:
    FixedArmPose() : ArmPose(Goal()) {}
};

ArmGoal crossedOnChest()
{
    // The wrists rest on the far arm, the right forearm lying in front of the left.
    return {Part::UpperSpine, Vec3(-0.12f, 1.31f, 0.15f), Vec3(0.12f, 1.35f, 0.24f), Vec3(1, -0.7f, -0.2f), 0.95f,
            0.0f, 0.7f, 1};
}
ArmGoal raisedAboveHead()
{
    return {Part::UpperSpine, Vec3(0.20f, 2.20f, 0.02f), Vec3(-0.20f, 2.20f, 0.02f), Vec3(1, 0, -0.4f), 0.97f, 0.35f};
}
ArmGoal wideOfHead()
{
    return {Part::UpperSpine, Vec3(0.80f, 1.85f, 0.0f), Vec3(-0.80f, 1.85f, 0.0f), Vec3(0, -1, -0.3f), 0.98f, 0.25f};
}
ArmGoal zombie()
{
    return {Part::UpperSpine, Vec3(0.20f, 1.42f, 0.62f), Vec3(-0.20f, 1.42f, 0.62f), Vec3(0.3f, -1, 0), 0.99f, 0.05f};
}
ArmGoal coveringFace()
{
    return {Part::UpperSpine, Vec3(0.05f, 1.63f, 0.19f), Vec3(-0.05f, 1.63f, 0.19f), Vec3(1, -1, 0), 0.9f, 0.1f, 0.5f};
}
ArmGoal protectingGroin()
{
    return {Part::Pelvis, Vec3(0.06f, 0.84f, 0.17f), Vec3(-0.06f, 0.84f, 0.17f), Vec3(1, 0, -0.6f), 0.97f};
}

// Conditional: only acts while a hand is behind the back, bringing it round to the side.
class HandsFromBehindBack : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        SimCharacter &ch = ctx.ch;
        float t = smoothstep(ctx.time / speedToSeconds(p.get("Speed")));
        float k = muscle(p.get("Strength"));
        float x = 0.17f + 0.25f * p.get("Hip width scale");
        Quat pelvis = ch.rotation(Part::Pelvis);
        Vec3 back = pelvis * Vec3(0, 0, -1);
        for (Side s : {Side::Left, Side::Right}) {
            Limb l = armOf(s);
            bool left = s == Side::Left;
            Vec3 hand = ch.pivot(l.end);
            float behind = (hand - ch.pivot(Part::MiddleSpine)).Dot(back);
            if (!mActive[left] && behind < 0.04f)
                continue;
            mActive[left] = true;
            Vec3 target = attached(ch, Part::Pelvis, Vec3(left ? x : -x, 0.86f, 0.04f));
            TwoBoneResult ik = armTo(ch, s, target, pelvis * Vec3(left ? 0.3f : -0.3f, 0, -1), 0.98f);
            m.drive(l.upper, mTween.at(l.upper, ik.upperLocal, t), k);
            m.drive(l.lower, mTween.at(l.lower, ik.lowerLocal, t), k * 0.8f);
        }
        m.holdPose(mTween.start(), legsMask() | spineMask(), p.get("Leg and torso stiffness"));
    }

private:
    Tween mTween;
    bool mActive[2] = {false, false};
};

// The point on an object nearest to `from` along the line to its centre, so that a limb aimed
// at a solid object touches it instead of driving into it.
Vec3 nearSurface(BehaviourContext &ctx, const ObjectRef &ref, Vec3 from, Vec3 centre)
{
    Vec3 ray = centre - from;
    if (ray.LengthSq() < 1e-6f)
        return centre;
    JPH::BodyInterface &bi = ctx.world.physics().system().GetBodyInterfaceNoLock();
    float nearest = 1.0f;
    for (JPH::BodyID id : ctx.world.objectBodies(ref)) {
        JPH::RayCastResult hit;
        if (bi.GetTransformedShape(id).CastRay(JPH::RRayCast(from, ray), hit))
            nearest = std::min(nearest, hit.mFraction);
    }
    return from + ray * nearest;
}

// Tracks a target object over time, optionally leading it by its velocity.
struct Tracker {
    Vec3 pos = Vec3::sZero();
    bool valid = false;
    float sinceUpdate = 1e9f;
    Vec3 predicted = Vec3::sZero();

    void update(BehaviourContext &ctx, const ObjectList &targets, bool predict, float rate, Vec3 offset,
                float trajectoryOffset, const Vec3 *from = nullptr)
    {
        valid = false;
        if (targets.empty())
            return;
        Vec3 p, v;
        if (!ctx.world.objectState(targets.back(), p, v))
            return;
        valid = true;
        if (from)
            p = nearSurface(ctx, targets.back(), *from, p);
        sinceUpdate += ctx.dt;
        if (!predict) {
            predicted = p;
        } else if (sinceUpdate >= rate || !mHad) {
            float lead = std::max(rate, 0.05f) * (1.0f + trajectoryOffset);
            predicted = p + v * lead;
            sinceUpdate = 0;
        }
        mHad = true;
        pos = predicted + offset;
    }

private:
    bool mHad = false;
};

// How the body helps the arms to something out of their reach: tipping forward from the hips,
// bending the knees and turning the shoulders towards it. Picked as the least of each that still
// brings the hands within reach, worked out from where the feet are rather than where the body
// already is, so it cannot chase itself.
class BodyReach {
public:
    void update(BehaviourContext &ctx, Muscles &m, const Vec3 *targets[2], float weight)
    {
        SimCharacter &ch = ctx.ch;
        const CharacterDef &def = ch.def();
        // Measured from the way the body faced when the reach began: twisting the shoulders turns
        // the pelvis back a little, and following it would chase the target round.
        if (!mHasHeading) {
            mHeading = ch.heading();
            mHasHeading = true;
        }
        Quat heading = mHeading;
        Vec3 feet = (soleCentre(ch, Side::Left) + soleCentre(ch, Side::Right)) * 0.5f;
        Vec3 hipMid = (def.part(Part::LeftUpperLeg).pivot + def.part(Part::RightUpperLeg).pivot) * 0.5f;
        float hipRest = hipMid.GetY() - restSoleCentre(def, Side::Left).GetY();
        float legLen = (def.part(Part::LeftUpperLeg).pivot - def.part(Part::LeftFoot).pivot).Length();

        // Which way to lean: towards the targets, seen from over the feet.
        Vec3 local[2];
        Vec3 sum = Vec3::sZero();
        for (int i = 0; i < 2; ++i)
            if (targets[i]) {
                local[i] = heading.Conjugated() * (*targets[i] - feet);
                sum += local[i];
            }
        float dirYaw = std::clamp(std::atan2(sum.GetX(), std::max(sum.GetZ(), 0.0f) + 0.05f), -1.6f, 1.6f);
        Vec3 dir(std::sin(dirYaw), 0, std::cos(dirYaw));
        Vec3 axis(dir.GetZ(), 0, -dir.GetX());
        float twist = 0.5f * std::clamp(dirYaw, -1.2f, 1.2f);

        float bestCost = 1e30f, stoop = 0, squat = 0;
        for (int a = 0; a <= 12; ++a) {
            for (int b = 0; b <= 4; ++b) {
                float th = 0.1f * float(a), q = 0.25f * float(b);
                Vec3 hip = Vec3(0, hipRest - q * 0.185f * legLen, 0) - dir * (0.22f * std::sin(th));
                Quat body = Quat::sRotation(axis, 1.5f * th) * Quat::sRotation(Vec3::sAxisY(), twist);
                float cost = 0.4f * th * th + 0.3f * q * q;
                for (Side side : {Side::Left, Side::Right}) {
                    if (!targets[int(side)])
                        continue;
                    Limb l = armOf(side);
                    Vec3 shoulder = hip + body * (def.part(l.upper).pivot - hipMid);
                    float arm = (def.part(l.upper).pivot - def.part(l.end).pivot).Length() + 0.12f;
                    float over = std::max(0.0f, (local[int(side)] - shoulder).Length() - arm);
                    cost += 300.0f * over * over + 5.0f * over;
                }
                if (cost < bestCost) {
                    bestCost = cost;
                    stoop = th;
                    squat = q;
                }
            }
        }
        float rate = clamp01(ctx.dt * 5.0f);
        mStoop += (stoop * weight - mStoop) * rate;
        mSquat += (squat * weight - mSquat) * rate;
        mTwist += (twist * weight - mTwist) * rate;
        if (ctx.reflexes) {
            ReflexGoals g;
            g.stoop = mStoop;
            g.stoopYaw = dirYaw;
            g.squat = mSquat;
            ctx.reflexes->ask(g);
        }
        // The spine curls on top of the hips, half as much again, towards the target, and turns
        // the shoulders round to it.
        float side = dirYaw - mTwist;
        Vec3 bendAxis(std::cos(side), 0, -std::sin(side));
        const Part spine[3] = {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine};
        const float flex[3] = {0.2f, 0.15f, 0.15f};
        for (int i = 0; i < 3; ++i)
            m.drive(spine[i], Quat::sRotation(Vec3::sAxisY(), mTwist / 3.0f) * Quat::sRotation(bendAxis, mStoop * flex[i]),
                    0.4f + 0.4f * weight);
    }

private:
    Quat mHeading = Quat::sIdentity();
    bool mHasHeading = false;
    float mStoop = 0, mSquat = 0, mTwist = 0;
};

class HandsReachAndLookAt : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        SimCharacter &ch = ctx.ch;
        m.holdPose(mTween.start(), legsMask() | maskOf({Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine}),
                   p.get("Leg and torso stiffness"));

        const Vec3 *reaching[2] = {nullptr, nullptr};
        float bodyWeight = 0.0f;
        for (Side s : {Side::Left, Side::Right}) {
            std::string pre = s == Side::Left ? "Left hand " : "Right hand ";
            Tracker &tr = mHands[int(s)];
            Vec3 offset(p.get(pre + "interception offset X"), p.get(pre + "interception offset Y"),
                        p.get(pre + "interception offset Z"));
            Limb l = armOf(s);
            Vec3 shoulder = ch.pivot(l.upper);
            tr.update(ctx, p.list(pre + "target"), p.flag(pre + "use prediction"), p.get(pre + "prediction rate"),
                      offset, p.get(pre + "trajectory offset"), &shoulder);
            if (!tr.valid)
                continue;
            float delay = p.get(pre + "delay");
            if (ctx.time < delay)
                continue;
            float tt = ctx.time - delay;
            float blend = p.get(pre + "blend");
            float ramp = blend > 0 ? clamp01(tt / blend) : 1.0f;
            float t = smoothstep(tt / speedToSeconds(p.get(pre + "speed")));
            reaching[int(s)] = &tr.pos;
            bodyWeight = std::max(bodyWeight, ramp * t);

            // Ease the commanded wrist position towards the target; "slowdown" softens the end. It
            // swings round the shoulder and stays drawn in until it lines up, so the hand arrives
            // from the near side rather than sweeping up into the object from below.
            Vec3 &cmd = mCommand[int(s)];
            if (!mHasCommand[int(s)]) {
                cmd = ch.pivot(l.end);
                mHasCommand[int(s)] = true;
            }
            float rate = lerp(3.0f, 14.0f, p.get(pre + "speed")) * (1.0f - 0.7f * p.get(pre + "slowdown"));
            float step = clamp01(rate * ctx.dt);
            Vec3 to = tr.pos - shoulder;
            to -= to.NormalizedOr(Vec3::sZero()) * 0.16f; // fingers, not the wrist, on the target
            Vec3 from = cmd - shoulder;
            Vec3 toDir = to.NormalizedOr(Vec3::sAxisZ());
            Vec3 dir = from.NormalizedOr(toDir);
            dir = fromRotationVector(toRotationVector(Quat::sFromTo(dir, toDir)) * step) * dir;
            float off = std::acos(std::clamp(dir.Dot(toDir), -1.0f, 1.0f));
            float radius = std::max(0.15f, to.Length() - 0.12f * smoothstep(off / 0.6f));
            float r = from.Length();
            cmd = shoulder + dir * (r + (radius - r) * step);
            Vec3 out = ch.rotation(Part::UpperSpine) * Vec3(s == Side::Left ? 1.0f : -1.0f, -0.6f, -0.3f);
            float ext = lerp(0.6f, 0.99f, p.get(pre + "maximum arm extension"));
            TwoBoneResult ik = armTo(ch, s, cmd, out, ext);

            // Point the hand along the reach, so the fingers are what meet the target.
            Quat forearm = ch.rotation(l.lower);
            Quat hand = forearm.Conjugated() * Quat::sFromTo(forearm * -Vec3::sAxisY(), toDir) * forearm;
            if (p.flag(pre + "palm facing")) {
                float o = (p.get(pre + "orientation") - 0.5f) * 2.0f;
                hand = hand * Quat::sRotation(Vec3::sAxisY(), (s == Side::Left ? 1.0f : -1.0f) * o * 0.8f);
            }
            // An arm still driving at full strength into something it has met shoves the whole body
            // away; let it go soft against whatever it is touching.
            float &blocked = mBlocked[int(s)];
            bool touching = ch.contact(l.end).touchingOther || ch.contact(l.lower).touchingOther;
            blocked += ((touching ? 1.0f : 0.0f) - blocked) * clamp01((touching ? 20.0f : 4.0f) * ctx.dt);
            float k = muscle(p.get(pre + "strength")) * ramp * (1.0f - 0.75f * blocked);
            m.drive(l.upper, mTween.at(l.upper, ik.upperLocal, t), k);
            m.drive(l.lower, mTween.at(l.lower, ik.lowerLocal, t), k * 0.9f);
            m.drive(l.end, mTween.at(l.end, hand, t), k * 0.4f);
            m.drive(l.shoulderOrHip, Quat::sIdentity(), k * 0.5f);
        }

        if (reaching[0] || reaching[1])
            mBody.update(ctx, m, reaching, bodyWeight);
        lookAt(ctx, m);
    }

private:
    void lookAt(BehaviourContext &ctx, Muscles &m)
    {
        const ParamValues &p = ctx.p;
        SimCharacter &ch = ctx.ch;
        mHead.update(ctx, p.list("Look at target"), false, 0, Vec3::sZero(), 0);
        if (!mHead.valid || ctx.time < p.get("Look at delay"))
            return;
        float blend = p.get("Look at blend");
        float ramp = blend > 0 ? clamp01((ctx.time - p.get("Look at delay")) / blend) : 1.0f;

        Vec3 eye = ch.pointOn(Part::Head, Vec3(0, 1.68f, 0.08f));
        Vec3 dir = (mHead.pos - eye).NormalizedOr(ch.rotation(Part::Head) * Vec3::sAxisZ());
        Quat chest = ch.rotation(Part::UpperSpine);
        Vec3 localDir = chest.Conjugated() * dir;
        // Turn the face (rest +Z) towards the target, limited to what a neck can do.
        float yaw = std::clamp(std::atan2(localDir.GetX(), localDir.GetZ()), -1.3f, 1.3f);
        float pitch = std::clamp(-std::asin(std::clamp(localDir.GetY(), -1.0f, 1.0f)), -0.9f, 0.8f);
        Quat face = Quat::sRotation(Vec3::sAxisY(), yaw) * Quat::sRotation(Vec3::sAxisX(), pitch);
        if (p.flag("Use up vector")) {
            Vec3 upLocal = chest.Conjugated() * Vec3(p.get("Up vector X"), p.get("Up vector Y"), p.get("Up vector Z"));
            float roll = std::clamp(std::atan2(-upLocal.GetX(), upLocal.GetY()), -0.5f, 0.5f);
            face = Quat::sRotation(Vec3::sAxisZ(), roll) * face;
        }
        Vec3 rv = toRotationVector(face);
        float speed = p.get("Look at speed");
        Vec3 &cur = mLook;
        cur += (rv - cur) * clamp01(lerp(2.0f, 12.0f, speed) * ctx.dt);
        Quat half = fromRotationVector(cur * 0.45f);
        float k = 0.7f * ramp;
        m.drive(Part::Neck, half, k);
        m.drive(Part::Head, fromRotationVector(cur * 0.55f), k);
    }

    Tween mTween;
    BodyReach mBody;
    Tracker mHands[2];
    Tracker mHead;
    Vec3 mCommand[2] = {Vec3::sZero(), Vec3::sZero()};
    bool mHasCommand[2] = {false, false};
    float mBlocked[2] = {0.0f, 0.0f};
    Vec3 mLook = Vec3::sZero();
};

class LegsReach : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        SimCharacter &ch = ctx.ch;
        m.holdPose(mTween.start(), armsMask() | spineMask(), p.get("Arms and torso stiffness"));
        // With one leg reaching, the weight goes onto the other before it lifts.
        bool wanted[2];
        for (Side s : {Side::Left, Side::Right}) {
            std::string pre = s == Side::Left ? "Left leg " : "Right leg ";
            wanted[int(s)] = !p.list(pre + "target").empty() && ctx.time >= p.get(pre + "delay");
        }
        int lone = wanted[0] != wanted[1] ? (wanted[0] ? 0 : 1) : -1;
        // Fading out at the end, the leg is given back to be put down.
        bool ending = ctx.duration > 0.0f && ctx.time >= ctx.duration;
        if (lone >= 0 && ctx.reflexes && !ending) {
            ReflexGoals g;
            g.freeLeg = lone;
            ctx.reflexes->ask(g);
            // Nothing balancing takes the weight off it within a second: go anyway.
            mWaited += ctx.dt;
            if (ctx.reflexes->freeLeg() == lone || mWaited > 1.0f)
                mFree = true;
        } else if (!ending) {
            mFree = true;
        }
        for (Side s : {Side::Left, Side::Right}) {
            std::string pre = s == Side::Left ? "Left leg " : "Right leg ";
            Tracker &tr = mLegs[int(s)];
            Vec3 offset(p.get(pre + "interception offset X"), p.get(pre + "interception offset Y"),
                        p.get(pre + "interception offset Z"));
            Limb l = legOf(s);
            Vec3 hip = ch.pivot(l.upper);
            tr.update(ctx, p.list(pre + "target"), p.flag(pre + "use prediction"), p.get(pre + "prediction rate"),
                      offset, p.get(pre + "trajectory offset"), &hip);
            if (!tr.valid || !mFree || ctx.time < p.get(pre + "delay") || (ending && lone == int(s)))
                continue;
            mFreeFor[int(s)] += ctx.dt;
            float tt = mFreeFor[int(s)];
            float blend = p.get(pre + "blend");
            float ramp = blend > 0 ? clamp01(tt / blend) : 1.0f;
            Vec3 &cmd = mCommand[int(s)];
            if (!mHasCommand[int(s)]) {
                cmd = ch.pivot(l.end);
                mHasCommand[int(s)] = true;
            }
            float rate = lerp(3.0f, 14.0f, p.get(pre + "speed")) * (1.0f - 0.7f * p.get(pre + "slowdown"));
            cmd += (tr.pos - cmd) * clamp01(rate * ctx.dt);
            float ext = lerp(0.6f, 0.99f, p.get(pre + "maximum leg extension"));
            TwoBoneResult ik = legTo(ch, s, cmd, ch.rotation(Part::Pelvis) * Vec3(0, 0, 1), ext);
            // Soft against whatever it has met, as the hands are, rather than shoving the body off.
            float &blocked = mBlocked[int(s)];
            bool touching = ch.contact(l.end).touchingOther || ch.contact(l.lower).touchingOther;
            blocked += ((touching ? 1.0f : 0.0f) - blocked) * clamp01((touching ? 20.0f : 4.0f) * ctx.dt);
            float k = muscle(p.get(pre + "strength")) * ramp * (1.0f - 0.75f * blocked);
            float t = smoothstep(tt / speedToSeconds(p.get(pre + "speed")));
            m.drive(l.upper, mTween.at(l.upper, ik.upperLocal, t), k);
            m.drive(l.lower, mTween.at(l.lower, ik.lowerLocal, t), k);
            m.drive(l.end, Quat::sIdentity(), k * 0.5f);
        }
    }

private:
    Tween mTween;
    Tracker mLegs[2];
    Vec3 mCommand[2] = {Vec3::sZero(), Vec3::sZero()};
    bool mHasCommand[2] = {false, false};
    float mBlocked[2] = {0.0f, 0.0f};
    bool mFree = false;
    float mWaited = 0.0f;
    float mFreeFor[2] = {0.0f, 0.0f};
};

std::vector<ParamDef> armPoseParams(float speed, float strength, float legTorso, float noise)
{
    return {pFloat("Speed", 0, 1, speed), pFloat("Strength", 0, 1, strength),
            pFloat("Leg and torso stiffness", 0, 1, legTorso), pFloat("Noise level", 0, 1, noise), pSeed()};
}

std::vector<ParamDef> reachParams(const std::string &pre, bool hand)
{
    std::vector<ParamDef> v;
    v.push_back(pObjects(pre + "target"));
    v.push_back(pFloat(pre + "speed", 0, 1, 0.8f));
    v.push_back(pFloat(pre + "slowdown", 0, 1, 0.25f));
    v.push_back(pFloat(pre + "delay", 0, 1000, 0.0f, "Seconds before the limb starts to move."));
    v.push_back(pFloat(pre + "blend", 0, 1000, 0.0f, "Seconds until full strength."));
    v.push_back(pFloat(pre + "strength", 0, 1, 0.8f));
    if (hand) {
        v.push_back(pBool(pre + "palm facing", true));
        v.push_back(pFloat(pre + "orientation", 0, 1, 0.5f));
        v.push_back(pFloat(pre + "maximum arm extension", 0, 1, 1.0f));
    } else {
        v.push_back(pFloat(pre + "maximum leg extension", 0, 1, 1.0f));
    }
    v.push_back(pBool(pre + "use prediction", true));
    v.push_back(pFloat(pre + "prediction rate", 0, 10, hand ? 0.2f : 0.5f));
    v.push_back(pFloat(pre + "trajectory offset", -1, 1, 0.0f));
    v.push_back(pFloat(pre + "interception offset X", -10, 10, 0.0f));
    v.push_back(pFloat(pre + "interception offset Y", -10, 10, 0.0f));
    v.push_back(pFloat(pre + "interception offset Z", -10, 10, 0.0f));
    return v;
}

} // namespace

void reg::armPoses(std::vector<BehaviourInfo> &out)
{
    using C = BehaviourCategory;
    out.push_back({"Arms Crossed On Chest", C::HandsAndArms, false, "Moves the arms in and across the chest.",
                   armPoseParams(0.6f, 0.6f, 0.5f, 0.0f), make<FixedArmPose<crossedOnChest>>()});
    out.push_back({"Arms Raised Above Head", C::HandsAndArms, false, "Raises the arms and stretches them upwards.",
                   armPoseParams(0.8f, 0.5f, 0.5f, 0.17f), make<FixedArmPose<raisedAboveHead>>()});
    out.push_back({"Arms Wide Of Head", C::HandsAndArms, false, "Raises the arms out sideways.",
                   armPoseParams(0.7f, 0.5f, 0.5f, 0.0f), make<FixedArmPose<wideOfHead>>()});
    out.push_back({"Arms Zombie", C::HandsAndArms, false, "Stretches the arms out in front.",
                   armPoseParams(0.6f, 0.6f, 0.5f, 0.0f), make<FixedArmPose<zombie>>()});
    out.push_back({"Hands Covering Face", C::HandsAndArms, false, "Brings the hands up across the face.",
                   armPoseParams(0.6f, 0.6f, 0.5f, 0.0f), make<FixedArmPose<coveringFace>>()});

    std::vector<ParamDef> groin = {pFloat("Speed", 0, 1, 0.65f), pFloat("Strength", 0, 1, 0.5f),
                                   pFloat("Leg and torso stiffness", 0, 1, 0.8f)};
    out.push_back({"Hands Protecting Groin", C::HandsAndArms, false, "Moves the hands down across the groin.", groin,
                   make<FixedArmPose<protectingGroin>>()});

    out.push_back({"Hands From Behind Back",
                   C::HandsAndArms,
                   true,
                   "If the hands are behind the back, brings them round to the sides.",
                   {pFloat("Hip width scale", 0, 1, 0.4f), pFloat("Speed", 0, 1, 0.5f), pFloat("Strength", 0, 1, 0.4f),
                    pFloat("Leg and torso stiffness", 0, 1, 0.5f)},
                   make<HandsFromBehindBack>()});

    std::vector<ParamDef> reach = {pFloat("Leg and torso stiffness", 0, 1, 0.8f),
                                   pObjects("Look at target"),
                                   pFloat("Look at delay", 0, 1000, 0.0f),
                                   pFloat("Look at blend", 0, 1000, 0.0f),
                                   pFloat("Look at speed", 0, 1, 0.5f),
                                   pBool("Use up vector", true),
                                   pFloat("Up vector X", -1, 1, 0.0f),
                                   pFloat("Up vector Y", -1, 1, 1.0f),
                                   pFloat("Up vector Z", -1, 1, 0.0f)};
    for (auto &d : reachParams("Left hand ", true))
        reach.push_back(d);
    for (auto &d : reachParams("Right hand ", true))
        reach.push_back(d);
    out.push_back({"Hands Reach And Look At", C::HandsAndArms, false,
                   "Reaches each hand towards its target object and turns the head to look at another.", reach,
                   make<HandsReachAndLookAt>()});

    std::vector<ParamDef> legs = {pFloat("Arms and torso stiffness", 0, 1, 0.8f)};
    for (auto &d : reachParams("Left leg ", false))
        legs.push_back(d);
    for (auto &d : reachParams("Right leg ", false))
        legs.push_back(d);
    out.push_back({"Legs Reach", C::Legs, false, "Reaches each leg towards its target object.", legs,
                   make<LegsReach>()});
}

} // namespace rd
