#include "behaviours/Falling.h"
#include "behaviours/Motor.h"
#include "behaviours/Oscillators.h"
#include "behaviours/Reflexes.h"
#include "behaviours/Registry.h"
#include "behaviours/Standing.h"
#include "character/StandardCharacter.h"

#include <cmath>

namespace rd {

using namespace control;

namespace {
constexpr float kGravity = 9.81f;

Quat limitDorsiflex(Quat ankle, float max)
{
    float a = 2.0f * std::asin(std::clamp(ankle.GetX(), -1.0f, 1.0f));
    return a < -max ? (Quat::sRotation(Vec3::sAxisX(), -max - a) * ankle).Normalized() : ankle;
}

float legLength(const CharacterDef &def)
{
    Limb l = legOf(Side::Left);
    return (def.part(l.lower).pivot - def.part(l.upper).pivot).Length() +
           (def.part(l.end).pivot - def.part(l.lower).pivot).Length();
}

Vec3 ankleAboveSole(const CharacterDef &def)
{
    return def.part(Part::LeftFoot).pivot - restSoleCentre(def, Side::Left);
}
} // namespace

void StandingController::updateHeading(const SimCharacter &ch, float dt, bool locked)
{
    mDt = dt;
    ++mFrame;
    Quat now = ch.heading();
    if (!headingSet) {
        heading = now;
        headingSet = true;
        return;
    }
    if (!locked)
        heading = slerp(heading, now, clamp01(dt * 2.0f));
}

StandState StandingController::measure(const SimCharacter &ch) const
{
    StandState s;
    s.feetDown[0] = ch.footOnGround(Side::Left);
    s.feetDown[1] = ch.footOnGround(Side::Right);
    float m = ch.totalMass();
    s.com = ch.centreOfMass();
    if (extraMass > 0)
        s.com = (s.com * m + extraMassPos * extraMass) / (m + extraMass);
    s.comVel = ch.centreOfMassVelocity();

    Vec3 soles[2] = {soleCentre(ch, Side::Left), soleCentre(ch, Side::Right)};
    int n = 0;
    Vec3 sum = Vec3::sZero();
    for (int i = 0; i < 2; ++i) {
        if (s.feetDown[i]) {
            sum += soles[i];
            ++n;
        }
    }
    s.support = n ? sum / float(n) : (soles[0] + soles[1]) * 0.5f;
    s.ground = s.support.GetY();

    float h = std::max(0.3f, s.com.GetY() - s.ground);
    float omega = std::sqrt(kGravity / h);
    s.capture = horizontal(s.com + s.comVel / omega);

    Vec3 fwd = heading * Vec3::sAxisZ();
    Vec3 left = heading * Vec3::sAxisX();
    Vec3 base = horizontal(s.support);
    if (freeLeg >= 0)
        base += (horizontal(soles[1 - freeLeg]) - base) * freeShift;
    s.target = base + comOffset * 0.15f + fwd * (pitchOffset * 0.15f) + horizontal(sway);
    if (s.bothFeetDown() && freeLeg < 0)
        s.target += left * (0.045f * weight * bodyScale(ch.def()));
    s.error = s.capture - s.target;
    s.imbalance = s.error.Length();

    Vec3 a = horizontal(soles[0]), b = horizontal(soles[1]);
    if (s.feetDown[0] != s.feetDown[1])
        a = b = s.feetDown[0] ? a : b;
    Vec3 ab = b - a;
    float t = ab.LengthSq() > 1e-6f ? clamp01((s.capture - a).Dot(ab) / ab.LengthSq()) : 0.0f;
    s.outside = (s.capture - (a + ab * t)).Length();

    float pelvisAbove = ch.pivot(Part::Pelvis).GetY() - s.ground;
    s.upright = trunkTilt(ch) < 0.75f + stoop && pelvisAbove > (0.55f - 0.3f * stoop) * bodyScale(ch.def());
    return s;
}

void StandingController::drive(SimCharacter &ch, Muscles &m, const StandState &s, int stanceOnly, float lean)
{
    const CharacterDef &def = ch.def();
    // A leg left free is someone else's to drive.
    auto carries = [&](Side side) {
        return stanceOnly >= 0 ? int(side) == stanceOnly : !(int(side) == freeLeg && freeShift >= 1.0f);
    };
    // The pelvis drops on the side of the leg not carrying the weight.
    float roll = stanceOnly < 0 ? 0.1f * weight : 0.0f;
    Quat rp = (heading * Quat::sRotation(Vec3::sAxisZ(), roll) * Quat::sRotation(Vec3::sAxisX(), lean) *
               Quat::sRotation(Vec3(std::cos(stoopYaw), 0, -std::sin(stoopYaw)), stoop)).Normalized();
    // On one leg, solve against a pelvis between where it is and where it should be. Solving
    // against the ideal pelvis alone swings the planted leg by the whole trunk error and kicks
    // the foot off the ground instead of righting the trunk. Standing on one leg by choice, there
    // is time to right it properly.
    if (stanceOnly >= 0)
        rp = slerp(ch.rotation(Part::Pelvis), rp, freeLeg >= 0 ? 0.75f : 0.4f).Normalized();
    Vec3 pelvisNow = ch.pivot(Part::Pelvis);

    const float size = bodyScale(def);
    Vec3 shift = -s.error * (0.9f * feedback);
    float len = shift.Length();
    if (len > 0.15f * size)
        shift *= 0.15f * size / len;

    float ankles = 0;
    int n = 0;
    for (Side side : {Side::Left, Side::Right}) {
        if (!carries(side))
            continue;
        ankles += ch.pivot(legOf(side).end).GetY();
        ++n;
    }
    ankles /= float(std::max(n, 1));
    const PartDef &pelvis = def.part(Part::Pelvis);
    float hipToPelvis = pelvis.pivot.GetY() - def.part(Part::LeftUpperLeg).pivot.GetY();
    float height = ankles + legLength(def) * lerp(0.80f, 0.985f, pelvisHeight) + hipToPelvis;
    Vec3 desired(pelvisNow.GetX() + shift.GetX(), height, pelvisNow.GetZ() + shift.GetZ());

    // No higher than the feet can be reached from. A foot out of reach has its leg driven dead
    // straight, and two of those throw the body into the air.
    float reach = legLength(def);
    for (Side side : {Side::Left, Side::Right}) {
        if (!reachLimit || !carries(side))
            continue;
        Vec3 hip = desired + rp * (def.part(legOf(side).upper).pivot - pelvis.pivot);
        Vec3 ankle = ch.pivot(legOf(side).end);
        float flat = horizontal(hip - ankle).Length();
        float top = ankle.GetY() + std::sqrt(std::max(0.0f, reach * reach - flat * flat));
        desired.SetY(desired.GetY() - std::max(0.0f, hip.GetY() - top));
    }
    // On both feet, rise from wherever the pelvis is when this takes over, at the pace of
    // someone straightening up, rather than springing to full height.
    if (stanceOnly < 0) {
        if (mDrivenFrame < mFrame - 1)
            mHeight = std::min(desired.GetY(), pelvisNow.GetY());
        mDrivenFrame = mFrame;
        mHeight = std::min(desired.GetY(), mHeight + riseSpeed * mDt);
        desired.SetY(mHeight);
    }

    for (Side side : {Side::Left, Side::Right}) {
        if (!carries(side))
            continue;
        Limb l = legOf(side);
        Vec3 hip = desired + rp * (def.part(l.upper).pivot - pelvis.pivot);
        TwoBoneResult ik = solveTwoBone(def, l, rp, hip, ch.pivot(l.end), heading * Vec3::sAxisZ(), 0.995f);
        Quat shank = rp * ik.upperLocal * ik.lowerLocal;
        Quat foot = yawOnly(ch.rotation(l.end));
        // Heavily damped, as real muscle loses force the faster it shortens: legs that snap
        // straight like springs bounce the body and kick it off its feet.
        m.drive(l.upper, ik.upperLocal, legStiffness, legDamping);
        m.drive(l.lower, ik.lowerLocal, legStiffness, legDamping);
        // Standing on both feet the whole body pivots on the ankles; soft ankles let it sag into
        // a lean that never comes back.
        m.drive(l.end, limitDorsiflex(localFor(shank, foot), maxDorsiflex), legStiffness * (stanceOnly < 0 ? 1.7f : 0.9f));
    }
    // The trunk bends against the imbalance, forward when tipping backwards, arching a little when
    // tipping forwards and sideways away from a sideways tip; at ease the shoulders tilt back against the pelvis and the
    // chest opens on the in-breath. The head is left to the reflexes, which keep it level and
    // looking about.
    Vec3 e = heading.Conjugated() * s.error / size;
    // Only on one leg: on both, bending at the hips shoves the pelvis the other way and feeds the
    // very error it answers.
    float flex = stanceOnly < 0 ? 0.0f : std::clamp(-e.GetZ() * 1.5f, -0.1f, 0.35f);
    float bend = std::clamp(e.GetX() * 1.2f, -0.12f, 0.12f);
    const float share[3] = {0.5f, 0.3f, 0.2f};
    const float inhale[3] = {0.0f, -0.012f, -0.025f};
    const Part spine[3] = {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine};
    for (int i = 0; i < 3; ++i)
        m.drive(spine[i],
                Quat::sRotation(Vec3::sAxisZ(), bend * share[i] - 0.45f * roll) *
                    Quat::sRotation(Vec3::sAxisX(), flex * share[i] + inhale[i] * breath),
                trunkStiffness);
}

namespace {

void balanceArms(BehaviourContext &ctx, Muscles &m, const StandingController &ctrl, const StandState &s, float strength)
{
    // Arms go out against the imbalance: thrown forward when tipping backwards, a little back when
    // tipping forwards, out to the far side when tipping sideways, elbows bending as it gets
    // worse. One arm leads and the other goes less far. Only held, so anything else using the arms
    // wins.
    Quat inv = ctrl.heading.Conjugated();
    Vec3 e = inv * s.error / bodyScale(ctx.ch.def());
    float lateral = std::clamp(e.GetX() * 6.0f, -1.0f, 1.0f);
    float back = std::clamp(-e.GetZ() * 6.0f, 0.0f, 1.0f);
    float ahead = std::clamp(e.GetZ() * 6.0f, 0.0f, 1.0f);
    float urgency = std::max({std::fabs(lateral), back, ahead});
    int lead = ctx.reflexes ? ctx.reflexes->leadArm() : 0;
    for (Side side : {Side::Left, Side::Right}) {
        Limb l = armOf(side);
        bool left = side == Side::Left;
        float share = int(side) == lead ? 1.0f : 0.7f;
        float out = 0.12f + share * (0.9f * std::max(0.0f, left ? -lateral : lateral) + 0.25f * urgency);
        float flex = share * (-1.3f * back + 0.4f * ahead);
        Quat shoulder = Quat::sRotation(Vec3::sAxisZ(), out) * Quat::sRotation(Vec3::sAxisX(), flex);
        if (!left)
            shoulder = mirrorQuat(shoulder);
        float k = strength * (1.0f + 0.6f * urgency);
        m.hold(l.upper, shoulder, k);
        m.hold(l.lower, Quat::sRotation(-Vec3::sAxisX(), 0.35f + 0.6f * urgency * share), k * 0.7f);
        m.hold(l.shoulderOrHip, Quat::sIdentity(), k * 0.6f);
        m.hold(l.end, Quat::sIdentity(), k * 0.3f);
    }
}

// Protective stepping. Picks the foot to move, places it under where the body is heading and
// repeats until the character is back in balance or runs out of steps.
class Stepper {
public:
    int maxSteps = 5;
    bool windmill = true;
    bool squarely = false;
    float armsSpeed = 0.8f;
    float armsStrength = 0.6f;
    float threshold = 0.15f;
    bool predictGround = true;
    float groundHeight = 0.0f;
    float settleSpeed = 1.0f; // keep stepping until the body is slower than this

    bool done = false;
    bool failed = false;
    int steps = 0;

    // `foot` picks the foot to step with; -1 leaves it to the step planner.
    void begin(SimCharacter &ch, StandingController &ctrl, const StandState &s)
    {
        done = failed = false;
        steps = 0;
        mTime = 0;
        plan(ch, ctrl, s, -1);
    }

    void update(BehaviourContext &ctx, Muscles &m, StandingController &ctrl)
    {
        SimCharacter &ch = ctx.ch;
        mTime += ctx.dt;
        mPhase += ctx.dt;
        StandState s = ctrl.measure(ch);
        if (!s.upright) {
            failed = true;
            return;
        }

        float tau = clamp01(mPhase / mDuration);
        // Keep re-aiming while the foot is still in the air; the capture point keeps moving.
        if (tau < 0.85f) {
            Vec3 aim = landing(ch, ctrl, s, mSwing, (1.0f - tau) * mDuration);
            mTo = mTo + (aim - mTo) * 0.3f;
        }
        // Lift first, then carry the foot over, then put it down. Moving a foot that still
        // carries weight drags it and twists the pelvis instead.
        float travel = smoothstep((tau - 0.2f) / 0.7f);
        float lift = smoothstep(tau / 0.2f) * (1.0f - smoothstep((tau - 0.65f) / 0.35f));
        Vec3 sole = mFrom + (mTo - mFrom) * travel;
        sole += Vec3(0, 0.12f * bodyScale(ch.def()) * lift + 0.01f, 0);
        Vec3 ankle = sole + ctrl.heading * ankleAboveSole(ch.def());
        Limb l = legOf(mSwing);
        Quat pelvisRot = ch.rotation(Part::Pelvis);
        TwoBoneResult ik = legTo(ch, mSwing, ankle, ctrl.heading * Vec3::sAxisZ(), 0.99f);
        Quat shank = pelvisRot * ik.upperLocal * ik.lowerLocal;
        Quat foot = ctrl.heading * Quat::sRotation(Vec3::sAxisX(), -0.15f * std::sin(kPi * tau));
        m.drive(l.upper, ik.upperLocal, 1.1f);
        m.drive(l.lower, ik.lowerLocal, 1.0f);
        m.drive(l.end, limitDorsiflex(localFor(shank, foot), ctrl.maxDorsiflex), 0.6f);

        // Stance leg holds the pelvis up and the trunk leaning slightly against the fall.
        StandingController stance = ctrl;
        stance.feedback = 0.0f;
        stance.legStiffness = 1.0f;
        stance.trunkStiffness = 0.9f;
        stance.pelvisHeight = std::min(ctrl.pelvisHeight, 0.7f);
        float fwdError = s.error.Dot(ctrl.heading * Vec3::sAxisZ());
        stance.drive(ch, m, s, int(mStance), -std::clamp(fwdError * 0.8f, -0.2f, 0.2f));

        if (windmill) {
            // The windmill gives the arms over to the reflexes as a hit becomes certain.
            std::array<JointDrive, kNumParts> below = ch.drives();
            WindmillArms arms;
            arms.velocity = 0.4f + 0.6f * armsSpeed;
            // Arms thrown out low with bent elbows, not held up in a T.
            arms.shoulderAmp = 0.3f;
            arms.zxOffset = -0.6f;
            arms.elbowBend = 1.0f;
            arms.elbowAmp = 0.6f;
            arms.assist = true;
            arms.drive(m, mTime, armsStrength, clamp01(mTime / 0.2f));
            if (ctx.reflexes)
                m.blendOver(below, armsMask(), 1.0f - smoothstep(ctx.reflexes->impact() * 2.0f));
        } else {
            balanceArms(ctx, m, ctrl, s, muscle(armsStrength) * 0.6f);
        }

        const float size = bodyScale(ch.def());
        float miss = horizontal(soleCentre(ch, mSwing) - mTo).Length();
        bool landed = tau >= 1.0f || (tau > 0.6f && ch.footOnGround(mSwing) && miss < 0.15f * size);
        if (!landed)
            return;
        ++steps;
        StandState after = ctrl.measure(ch);
        // Caught once the capture point is back between the feet, even in a staggered stance.
        if (after.outside < 0.08f * size && horizontal(after.comVel).Length() < settleSpeed) {
            done = true;
            return;
        }
        if (steps >= maxSteps) {
            failed = true;
            return;
        }
        plan(ch, ctrl, after, int(mSwing));
    }

private:
    // Where the swing foot should land so that, at touchdown, it sits just beyond the capture
    // point. With the stance foot as the pivot the capture point runs away exponentially:
    // xi(t) = p + (xi0 - p) * exp(omega * t).
    Vec3 landing(SimCharacter &ch, StandingController &ctrl, const StandState &s, Side swing, float remaining)
    {
        Side stanceSide = swing == Side::Left ? Side::Right : Side::Left;
        Vec3 st = soleCentre(ch, stanceSide);
        const float size = bodyScale(ch.def());
        float h = std::max(0.5f * size, s.com.GetY() - st.GetY());
        float omega = std::sqrt(kGravity / h);
        Vec3 xi = s.capture;
        Vec3 predicted = horizontal(st) + (xi - horizontal(st)) * std::exp(omega * std::max(remaining, 0.0f));
        Vec3 dir = (predicted - horizontal(st)).NormalizedOr(ctrl.heading * Vec3::sAxisZ());
        float speed = horizontal(s.comVel).Length();
        Vec3 land = predicted + dir * (0.05f * size + 0.08f * speed);

        // Land outside the capture point sideways so the next step has something to push
        // against, never cross the legs, and never step further than a leg can reach.
        Vec3 left = ctrl.heading * Vec3::sAxisX();
        float side = swing == Side::Left ? 1.0f : -1.0f;
        float beyond = (land - predicted).Dot(left) * side;
        if (beyond < 0.14f * size)
            land += left * ((0.14f * size - beyond) * side);
        Vec3 d = horizontal(land - st);
        float out = d.Dot(left) * side;
        if (out < 0.15f * size)
            d += left * ((0.15f * size - out) * side);
        if (d.Length() > 0.8f * size)
            d = d.Normalized() * 0.8f * size;
        float ground = predictGround ? st.GetY() : groundHeight;
        return Vec3(st.GetX() + d.GetX(), ground, st.GetZ() + d.GetZ());
    }

    void plan(SimCharacter &ch, StandingController &ctrl, const StandState &s, int lastSwing)
    {
        Vec3 fwd = ctrl.heading * Vec3::sAxisZ();
        Vec3 left = ctrl.heading * Vec3::sAxisX();
        Vec3 soles[2] = {soleCentre(ch, Side::Left), soleCentre(ch, Side::Right)};

        Side swing;
        float lateral = s.error.Dot(left);
        if (lastSwing >= 0) {
            swing = lastSwing == 0 ? Side::Right : Side::Left;
        } else if (std::fabs(lateral) > 0.6f * std::fabs(s.error.Dot(fwd))) {
            swing = lateral > 0 ? Side::Left : Side::Right;
        } else {
            // Step with the foot further from where the body is heading (the trailing foot).
            float dl = horizontal(soles[0] - s.capture).LengthSq();
            float dr = horizontal(soles[1] - s.capture).LengthSq();
            swing = dl > dr ? Side::Left : Side::Right;
        }
        mDuration = 0.3f;
        mTo = landing(ch, ctrl, s, swing, mDuration);
        mFrom = soles[int(swing)];
        mSwing = swing;
        mStance = swing == Side::Left ? Side::Right : Side::Left;
        mPhase = 0;
        float dist = horizontal(mTo - mFrom).Length();
        mDuration = 0.24f + 0.2f * clamp01(dist / 0.6f);
    }

    Side mSwing = Side::Left;
    Side mStance = Side::Right;
    Vec3 mFrom = Vec3::sZero();
    Vec3 mTo = Vec3::sZero();
    float mPhase = 0.0f;
    float mDuration = 0.3f;
    float mTime = 0.0f;
};

// Stands on both feet and steps whenever the capture point leaves them. Shared by the
// behaviours that have to keep the character up: Balance itself, and Jump after it lands.
class Balancer {
public:
    StandingController ctrl;

    bool failed() const { return mFailed; }

    void startStepping(SimCharacter &ch, const StandState &s)
    {
        if (mStepping)
            return;
        stepper.begin(ch, ctrl, s);
        mStepping = true;
    }

    // Seconds during which being bent over or low does not count as having fallen, such as while
    // soaking up a landing.
    float grace = 0.0f;

    // As the reflexes become sure of a hard hit, balancing gives the body over to them instead of
    // carrying on with steps that can no longer save it.
    void update(BehaviourContext &ctx, Muscles &m, float threshold, bool arms)
    {
        std::array<JointDrive, kNumParts> below = ctx.ch.drives();
        control(ctx, m, threshold, arms);
        if (ctx.reflexes) {
            // Stepping, it keeps trying until a hit is all but certain, rather than half giving up
            // and taking feeble steps that only need more.
            float from = mStepping ? 0.6f : 0.3f;
            m.blendOver(below, kAllParts, 1.0f - smoothstep((ctx.reflexes->impact() - from) / 0.3f));
            // A flinch takes the arms for a moment before balancing has them back.
            m.blendOver(below, armsMask(), 1.0f - smoothstep(ctx.reflexes->startle() / 0.3f));
        }
    }

private:
    void control(BehaviourContext &ctx, Muscles &m, float threshold, bool arms)
    {
        SimCharacter &ch = ctx.ch;
        if (mFailed) {
            // Back on its feet and steady, say after something else landed a jump, it takes the
            // body up again.
            StandState s = ctrl.measure(ch);
            bool steady = s.upright && s.anyFootDown() && horizontal(s.comVel).Length() < 0.6f;
            mSteady = steady ? mSteady + ctx.dt : 0.0f;
            if (mSteady < 0.15f) {
                giveWay(ctx, m);
                return;
            }
            mFailed = false;
            mAirborne = 0.0f;
            mSinceStep = 0.0f;
        }
        ctrl.updateHeading(ch, ctx.dt, mStepping && stepper.squarely);
        float settled = mStepping ? 0.0f : smoothstep((mSinceStep - 0.5f) / 2.0f);
        Reflexes::Idle idle = ctx.reflexes ? ctx.reflexes->idle() : Reflexes::Idle{};
        ctrl.sway = idle.sway * settled;
        ctrl.weight = idle.weight * settled;
        ctrl.breath = idle.breath;
        if (ctx.reflexes) {
            const ReflexGoals &g = ctx.reflexes->goals();
            float rate = clamp01(ctx.dt * 6.0f);
            mStoop += (g.stoop - mStoop) * rate;
            mSquat += (g.squat - mSquat) * rate;
            mStoopYaw = g.stoopYaw;
            mWanted = g.freeLeg;
        }
        // A leg asked for: the weight eases over onto the other foot. Given back: it is put down
        // where it came from and the weight eases back onto both.
        if (mWanted >= 0 && !mStepping) {
            if (mHeldLeg != mWanted) {
                mHeldLeg = mWanted;
                mShift = 0.0f;
                mOnOneLeg = false;
            }
            mShift = std::min(1.0f, mShift + ctx.dt / 0.4f);
            mReturn = -1.0f;
        } else if (mHeldLeg >= 0) {
            if (mOnOneLeg && !mStepping) {
                if (mReturn < 0) {
                    mReturn = 0.0f;
                    mReturnFrom = ch.pivot(legOf(Side(mHeldLeg)).end);
                }
                mReturn += ctx.dt;
                if ((mReturn > 0.25f && ch.footOnGround(Side(mHeldLeg))) || mReturn > 0.6f)
                    mOnOneLeg = false;
            } else {
                mOnOneLeg = false;
                mShift = std::max(0.0f, mShift - ctx.dt / 0.4f);
                if (mShift <= 0.0f || mStepping)
                    mHeldLeg = -1;
            }
        }
        ctrl.stoop = mStepping ? 0.0f : mStoop;
        ctrl.stoopYaw = mStoopYaw;
        ctrl.freeLeg = mStepping ? -1 : mHeldLeg;
        // Fully over only once balanced on the other foot; until then the free leg still carries.
        ctrl.freeShift = mOnOneLeg ? 1.0f : std::min(smoothstep(mShift), 0.99f);
        StandState s = ctrl.measure(ch);
        grace = std::max(0.0f, grace - ctx.dt);
        // A moment with both feet off the ground, a hop or a scuffed step, is not a fall.
        mAirborne = s.anyFootDown() ? 0.0f : mAirborne + ctx.dt;
        if (!mStepping) {
            if ((!s.upright && grace <= 0.0f) || mAirborne > 0.25f) {
                mFailed = true;
                return;
            }
            // On one leg by choice, a step would take the leg that is busy; only when really going.
            float limit = (ctrl.freeLeg >= 0 ? std::max(threshold, 0.3f) : threshold) * bodyScale(ch.def());
            if (threshold < 0.999f && s.outside > limit) {
                stepper.threshold = threshold;
                stepper.begin(ch, ctrl, s);
                mStepping = true;
            } else {
                mSinceStep += ctx.dt;
                // Straighten up slowly after a stumble rather than springing back to full height.
                float height = ctrl.pelvisHeight;
                ctrl.pelvisHeight = std::min({height, lerp(0.7f, 1.0f, smoothstep(mSinceStep / 1.5f)), 1.0f - mSquat});
                // Once the weight is over the other foot, stand on that one alone.
                bool asked = mWanted >= 0 && mWanted == mHeldLeg;
                if (asked && !mOnOneLeg) {
                    mLiftedFrom = soleCentre(ch, Side(mHeldLeg));
                    mOnOneLeg = ctrl.freeShift >= 0.99f && s.imbalance < 0.04f;
                }
                if (ctx.reflexes && asked && mOnOneLeg)
                    ctx.reflexes->setFreeLeg(mHeldLeg);
                ctrl.drive(ch, m, s);
                if (mOnOneLeg && !asked)
                    putDown(ch, m);
                ctrl.pelvisHeight = height;
                if (arms)
                    balanceArms(ctx, m, ctrl, s, 0.35f);
                else
                    m.holdPose(relaxedStandingPose(), armsMask(), 0.3f);
                return;
            }
        }
        stepper.update(ctx, m, ctrl);
        if (stepper.done) {
            mStepping = false;
            mSinceStep = 0;
        } else if (stepper.failed) {
            mFailed = true;
        }
    }

public:
    Stepper stepper;

private:
    // Once balance is lost the fall is left to the reflexes, which buckle the legs and put the
    // hands out.
    void giveWay(BehaviourContext &ctx, Muscles &)
    {
        if (ctx.reflexes) {
            ReflexGoals g{0.8f, -1.0f, -1.0f, 0.5f};
            g.recover = 1.0f;
            ctx.reflexes->ask(g);
        }
    }

    bool mStepping = false;
    bool mFailed = false;
    float mSinceStep = 10.0f;
    float mAirborne = 0.0f;
    float mSteady = 0.0f;
    float mStoop = 0.0f;
    float mSquat = 0.0f;
    float mStoopYaw = 0.0f;
    // The free leg: the one asked for this step, the one held off the ground (until put back),
    // how far the weight is over the other foot, 0..1, and the seconds spent putting it down.
    int mWanted = -1;
    int mHeldLeg = -1;
    float mShift = 0.0f;
    bool mOnOneLeg = false;
    float mReturn = -1.0f;
    Vec3 mReturnFrom = Vec3::sZero();
    Vec3 mLiftedFrom = Vec3::sZero();

    void putDown(SimCharacter &ch, Muscles &m)
    {
        Side side = Side(mHeldLeg);
        Limb l = legOf(side);
        float t = smoothstep(mReturn / 0.35f);
        Vec3 to = mLiftedFrom + ctrl.heading * ankleAboveSole(ch.def());
        float far = clamp01(horizontal(to - mReturnFrom).Length() / (0.15f * bodyScale(ch.def())));
        Vec3 ankle = mReturnFrom + (to - mReturnFrom) * t + Vec3(0, 0.08f * far * std::sin(kPi * t), 0);
        TwoBoneResult ik = legTo(ch, side, ankle, ctrl.heading * Vec3::sAxisZ(), 0.99f);
        Quat shank = ch.rotation(Part::Pelvis) * ik.upperLocal * ik.lowerLocal;
        m.drive(l.upper, ik.upperLocal, 0.9f);
        m.drive(l.lower, ik.lowerLocal, 0.9f);
        m.drive(l.end, limitDorsiflex(localFor(shank, ctrl.heading), ctrl.maxDorsiflex), 0.5f);
    }
};

class Balance : public Behaviour {
public:
    explicit Balance(bool props = false) : mProps(props) {}

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        StandingController &c = mBal.ctrl;
        c.pelvisHeight = p.get("Pelvis height", 1.0f);
        c.comOffset = Vec3(p.get("Centre of mass offset X"), 0, p.get("Centre of mass offset Z"));
        c.pitchOffset = p.get("Pitch offset");
        // Catching itself, the arms are thrown out against the tip, not wheeled round.
        mBal.stepper.windmill = false;
        if (mProps)
            foldProps(ctx);

        if (!mStarted) {
            c.updateHeading(ch, ctx.dt, false);
            StandState s = c.measure(ch);
            if (!s.anyFootDown() || !s.upright)
                return;
            mStarted = true;
        }
        mBal.update(ctx, m, p.get("Balance threshold", 0.15f), p.flag("Use arms"));
    }

private:
    void foldProps(BehaviourContext &ctx)
    {
        StandingController &c = mBal.ctrl;
        c.extraMass = 0;
        Vec3 sum = Vec3::sZero();
        for (const ObjectRef &r : ctx.p.list("Props")) {
            Vec3 pos, vel;
            float mass = ctx.world.objectMass(r);
            if (mass > 0 && ctx.world.objectState(r, pos, vel)) {
                sum += pos * mass;
                c.extraMass += mass;
            }
        }
        if (c.extraMass > 0)
            c.extraMassPos = sum / c.extraMass;
    }

    bool mStarted = false;
    bool mProps;
    Balancer mBal;
};

class BalanceWithProps : public Balance {
public:
    BalanceWithProps() : Balance(true) {}
};

class Stagger : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        Stepper &st = mBal.stepper;
        st.maxSteps = p.integer("Maximum steps");
        st.windmill = p.flag("Apply arms windmill");
        st.squarely = p.flag("Stagger squarely");
        st.armsSpeed = p.get("Arms speed");
        st.armsStrength = p.get("Arms strength");
        st.predictGround = p.flag("Predict ground height");
        st.groundHeight = p.get("Ground height");
        // A stagger carries on with the momentum of the knock instead of stopping as soon as the
        // feet are back under the body.
        st.settleSpeed = 0.35f;
        if (!mStarted) {
            mBal.ctrl.updateHeading(ch, ctx.dt, false);
            StandState s = mBal.ctrl.measure(ch);
            if (!s.anyFootDown() || !s.upright)
                return;
            mStarted = true;
        }
        // Reels from any knock, rather than standing its ground until it is about to fall; once
        // it has calmed down it can be knocked into another stagger.
        {
            StandState s = mBal.ctrl.measure(ch);
            float speed = horizontal(s.comVel).Length();
            mCalm = speed < 0.1f ? mCalm + ctx.dt : 0.0f;
            if (mCalm > 0.5f)
                mKnocked = false;
            if (!mKnocked && s.upright && s.anyFootDown() && speed > 0.2f) {
                mBal.startStepping(ch, s);
                mKnocked = true;
            }
        }
        mBal.update(ctx, m, 0.12f, true);
    }

private:
    bool mStarted = false;
    bool mKnocked = false;
    float mCalm = 0.0f;
    Balancer mBal;
};

// Crouch, drive off both legs, then fly with the legs ready to land.
class Jump : public Behaviour {
public:
    explicit Jump(bool dive = false) : mDive(dive) {}

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        float strength = p.get("Strength");
        float timing = p.get("Jump timing");
        mT += ctx.dt;
        switch (mPhase) {
        case Phase::Waiting: {
            mCtrl.updateHeading(ch, ctx.dt, false);
            StandState s = mCtrl.measure(ch);
            float forwardSpeed = ch.centreOfMassVelocity().Dot(ch.forward());
            if (!s.anyFootDown() || !s.upright || (mDive && forwardSpeed < 0.3f))
                return;
            mGround = s.ground;
            next(Phase::Crouch);
            [[fallthrough]];
        }
        case Phase::Crouch: {
            mCtrl.updateHeading(ch, ctx.dt, true);
            // A dive takes off from a run, so it goes with the body still moving.
            float crouchTime = mDive ? lerp(0.3f, 0.45f, timing) : lerp(0.3f, 0.6f, timing);
            float depth = smoothstep(mT / crouchTime);
            crouch(ch, m, depth);
            armsBack(m, depth);
            // Go once the weight is over the feet: pushing off with it behind them throws the
            // body backwards.
            if (mT >= crouchTime && (mDive || mOverFeet || mT > crouchTime + 0.3f))
                next(Phase::Launch);
            break;
        }
        case Phase::Launch: {
            float k = 1.0f + strength;
            // Hips first, then knees and ankles once the trunk is up: straightening everything at
            // once pushes the feet back along the ground and sends the body over forwards, which a
            // dive wants.
            if (mKneeAt < 0 && (mDive || trunkTilt(ch) < 0.3f || mT > 0.15f))
                mKneeAt = mT;
            float kneeAt = mKneeAt < 0 ? 1e9f : mKneeAt;
            float toe = 0.6f * smoothstep((mT - kneeAt - 0.03f) / 0.1f);
            for (Side side : {Side::Left, Side::Right}) {
                Limb l = legOf(side);
                m.drive(l.upper, Quat::sRotation(Vec3::sAxisX(), mDive ? 0.15f : 0.0f), k);
                m.drive(l.lower, Quat::sRotation(Vec3::sAxisX(), mKnee * (1.0f - smoothstep((mT - kneeAt) / 0.08f))), k);
                m.drive(l.end, Quat::sRotation(Vec3::sAxisX(), toe + mAnkle * (1.0f - smoothstep(mT / 0.1f))), k);
            }
            float lean = mDive ? 0.25f : 0.0f;
            for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
                m.drive(sp, Quat::sRotation(Vec3::sAxisX(), lean), 1.0f);
            armsForward(m, mDive ? -2.7f : -2.2f, 0.9f);
            if (mT > 0.3f || (mT > 0.1f && control::airborne(ch)))
                next(Phase::Flight);
            break;
        }
        case Phase::Flight: {
            if (mDive) {
                // Stretched out in the air; on touching down the arch gives so the legs follow the
                // chest down instead of carrying on over the top.
                if (mT > 0.1f && !control::airborne(ch))
                    mTouched = true;
                float give = mTouched ? 0.3f : 1.0f;
                armsForward(m, -2.2f, 0.7f * give);
                for (Side side : {Side::Left, Side::Right}) {
                    Limb l = legOf(side);
                    m.drive(l.upper, Quat::sRotation(Vec3::sAxisX(), mTouched ? 0.0f : 0.2f), 0.7f * give);
                    m.drive(l.lower, Quat::sRotation(Vec3::sAxisX(), 0.1f), 0.6f * give);
                }
                for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
                    m.drive(sp, Quat::sRotation(Vec3::sAxisX(), mTouched ? 0.0f : -0.1f), 0.7f * give);
            } else {
                legsToLanding(ch, m);
                for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
                    m.drive(sp, Quat::sIdentity(), 0.7f);
                armsForward(m, -0.6f, 0.5f);
            }
            bool down = ch.footOnGround(Side::Left) || ch.footOnGround(Side::Right);
            if (mT > 0.1f && down && !mDive)
                next(Phase::Land);
            break;
        }
        case Phase::Land: {
            // Soaks up the landing and lets go; staying up afterwards is Balance's job.
            std::array<JointDrive, kNumParts> below = ch.drives();
            mLanding.pelvisHeight = lerp(0.3f, 1.0f, smoothstep((mT - 0.1f) / 0.6f));
            mLanding.updateHeading(ch, ctx.dt, true);
            StandState s = mLanding.measure(ch);
            if (s.anyFootDown())
                mLanding.drive(ch, m, s);
            m.blendOver(below, kAllParts, 1.0f - smoothstep((mT - 0.6f) / 0.4f));
            break;
        }
        }
    }

private:
    enum class Phase { Waiting, Crouch, Launch, Flight, Land };

    void next(Phase p)
    {
        mPhase = p;
        mT = 0;
        if (p == Phase::Land) {
            mLanding = mCtrl;
            mLanding.pitchOffset = 0.0f;
            mLanding.legStiffness = 0.85f;
            mLanding.maxDorsiflex = 0.55f;
            mLanding.legDamping = 1.0f;
            mLanding.riseSpeed = 100.0f;
            mLanding.reachLimit = false;
        }
    }

    // Knees and hips bent, shins tilted forward over flat feet, trunk leaning so the weight stays
    // over the middle of the feet. The ankles keep it there: tilting the shins further forward
    // carries everything above them forward.
    void crouch(SimCharacter &ch, Muscles &m, float depth)
    {
        Vec3 fwd = mCtrl.heading * Vec3::sAxisZ();
        Vec3 soles = (soleCentre(ch, Side::Left) + soleCentre(ch, Side::Right)) * 0.5f;
        Vec3 com = ch.centreOfMass(), vel = ch.centreOfMassVelocity();
        float omega = std::sqrt(kGravity / std::max(0.3f, com.GetY() - soles.GetY()));
        float ahead = horizontal(com + vel / omega - soles).Dot(fwd);
        mOverFeet = std::fabs(ahead) < 0.03f && std::fabs(vel.Dot(fwd)) < 0.15f;

        float knee = 1.2f * depth;
        float ankle = 0.45f * depth + std::clamp(-ahead * 3.0f, -0.2f, 0.2f);
        float lean = 0.7f * depth;
        mAnkle = -ankle;
        mKnee = knee;
        for (Side side : {Side::Left, Side::Right}) {
            Limb l = legOf(side);
            m.drive(l.upper, Quat::sRotation(Vec3::sAxisX(), -(lean - ankle + knee)), 1.0f);
            m.drive(l.lower, Quat::sRotation(Vec3::sAxisX(), knee), 1.0f);
            m.drive(l.end, Quat::sRotation(Vec3::sAxisX(), -ankle), 1.2f);
        }
        for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
            m.drive(p, Quat::sIdentity(), 0.9f);
        m.drive(Part::Neck, Quat::sIdentity(), 0.5f);
        m.drive(Part::Head, Quat::sIdentity(), 0.4f);
    }

    // In the air, keeps the feet tucked up on the way up and then reaches them down to where the
    // centre of mass will come down, whichever way the body has turned.
    void legsToLanding(SimCharacter &ch, Muscles &m)
    {
        const CharacterDef &def = ch.def();
        Vec3 com = ch.centreOfMass(), vel = ch.centreOfMassVelocity();
        float drop = std::max(0.0f, com.GetY() - (mGround + 0.85f));
        float vy = vel.GetY();
        float tLand = (vy + std::sqrt(vy * vy + 2.0f * kGravity * drop)) / kGravity;
        Vec3 land = horizontal(com + vel * tLand) + mCtrl.heading * Vec3(0, 0, 0.05f);
        float reach = lerp(0.7f, 0.93f, smoothstep(-vy / 1.5f));
        Quat pelvisRot = ch.rotation(Part::Pelvis);
        Vec3 fwd = mCtrl.heading * Vec3::sAxisZ();
        for (Side side : {Side::Left, Side::Right}) {
            Limb l = legOf(side);
            Vec3 hip = ch.pivot(l.upper);
            Vec3 under = land + horizontal(mCtrl.heading * (def.part(l.upper).pivot - def.part(Part::Pelvis).pivot));
            Vec3 ankle = Vec3(under.GetX(), mGround + 0.09f, under.GetZ());
            Vec3 dir = (ankle - hip).NormalizedOr(-Vec3::sAxisY());
            ankle = hip + dir * (legLength(def) * reach);
            TwoBoneResult ik = solveTwoBone(def, l, pelvisRot, hip, ankle, fwd, 0.99f);
            Quat shank = pelvisRot * ik.upperLocal * ik.lowerLocal;
            m.drive(l.upper, ik.upperLocal, 0.9f);
            m.drive(l.lower, ik.lowerLocal, 0.9f);
            m.drive(l.end, localFor(shank, mCtrl.heading), 0.6f);
        }
    }

    void armsBack(Muscles &m, float t)
    {
        Quat back = Quat::sRotation(Vec3::sAxisX(), 0.6f * t);
        for (Side side : {Side::Left, Side::Right}) {
            Limb l = armOf(side);
            m.drive(l.upper, back, 0.6f);
            m.drive(l.lower, Quat::sRotation(-Vec3::sAxisX(), 0.3f), 0.5f);
        }
    }

    void armsForward(Muscles &m, float flex, float k)
    {
        for (Side side : {Side::Left, Side::Right}) {
            Limb l = armOf(side);
            Quat q = Quat::sRotation(Vec3::sAxisZ(), 0.15f) * Quat::sRotation(Vec3::sAxisX(), flex);
            m.drive(l.upper, side == Side::Left ? q : mirrorQuat(q), k);
            m.drive(l.lower, Quat::sRotation(-Vec3::sAxisX(), 0.15f), k * 0.8f);
        }
    }

    bool mDive;
    bool mTouched = false;
    Phase mPhase = Phase::Waiting;
    float mT = 0.0f;
    bool mOverFeet = false;
    float mAnkle = 0.0f;
    float mKnee = 0.0f;
    float mKneeAt = -1.0f;
    float mGround = 0.0f;
    StandingController mCtrl;
    StandingController mLanding;
};

class JumpAndDive : public Jump {
public:
    JumpAndDive() : Jump(true) {}
};

class LandAndCrouch : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        float legs = muscle(p.get("Legs strength"));
        if (mState == State::Waiting) {
            if (!control::airborne(ch) || trunkTilt(ch) > 0.6f)
                return;
            mState = State::Airborne;
            mT = 0;
        }
        mT += ctx.dt;
        if (mState == State::Airborne) {
            WindmillArms arms;
            arms.velocity = 0.3f + 0.7f * p.get("Arms urgency");
            arms.shoulderAmp = 0.35f;
            arms.zxOffset = -0.3f;
            arms.drive(m, mT, 0.5f, clamp01(mT / 0.2f));
            for (Side side : {Side::Left, Side::Right}) {
                Limb l = legOf(side);
                m.drive(l.upper, Quat::sRotation(Vec3::sAxisX(), -0.35f), legs);
                m.drive(l.lower, Quat::sRotation(Vec3::sAxisX(), 0.55f), legs);
                m.drive(l.end, Quat::sRotation(Vec3::sAxisX(), -0.1f), legs * 0.7f);
            }
            for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
                m.drive(sp, Quat::sIdentity(), 0.6f);
            if (ch.footOnGround(Side::Left) || ch.footOnGround(Side::Right)) {
                mState = State::Landed;
                mT = 0;
            }
            return;
        }
        mCtrl.updateHeading(ch, ctx.dt, false);
        StandState s = mCtrl.measure(ch);
        if (s.upright) {
            mCtrl.pelvisHeight = lerp(0.6f, 0.0f, smoothstep(mT / 0.25f));
            mCtrl.legStiffness = legs * 0.85f;
            mCtrl.drive(ch, m, s, -1, 0.3f);
            balanceArms(ctx, m, mCtrl, s, 0.35f);
        } else if (ctx.reflexes) {
            ctx.reflexes->ask({1.0f, -1.0f, p.get("Arms urgency"), -1.0f});
        }
    }

private:
    enum class State { Waiting, Airborne, Landed } mState = State::Waiting;
    StandingController mCtrl;
    float mT = 0;
};

class Tackle : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        SimCharacter &ch = ctx.ch;
        const ParamValues &p = ctx.p;
        Vec3 chestTarget, hipTarget, v;
        bool haveChest = !p.list("Upper spine target").empty() &&
                         ctx.world.objectState(p.list("Upper spine target").back(), chestTarget, v);
        bool haveHip = !p.list("Pelvis target").empty() &&
                       ctx.world.objectState(p.list("Pelvis target").back(), hipTarget, v);
        if (!haveChest && !haveHip)
            return;
        if (!haveChest)
            chestTarget = hipTarget + Vec3(0, 0.35f, 0);
        if (!haveHip)
            hipTarget = chestTarget - Vec3(0, 0.35f, 0);

        Vec3 chest = ch.pivot(Part::UpperSpine);
        Vec3 toTarget = horizontal(chestTarget - chest);
        float dist = toTarget.Length();
        if (!mEngaged) {
            float closing = ch.centreOfMassVelocity().Dot(toTarget.NormalizedOr(Vec3::sZero()));
            if (dist > 0.85f || closing < 0.8f)
                return;
            mEngaged = true;
            mT = 0;
        }
        mT += ctx.dt;
        float reachDur = p.get("Reach forward duration");
        float widenDur = p.get("Widen arms duration");
        Vec3 dir = toTarget.NormalizedOr(ch.forward());
        Vec3 side = Vec3::sAxisY().Cross(dir);
        float k = muscle(p.get("Arms strength"));
        float t = smoothstep(mT / speedToSeconds(p.get("Arms speed")));
        for (Side s : {Side::Left, Side::Right}) {
            Limb l = armOf(s);
            float sign = s == Side::Left ? 1.0f : -1.0f;
            Vec3 goal;
            if (mT < reachDur)
                goal = chest + dir * 0.6f;
            else if (mT < reachDur + widenDur)
                goal = chestTarget + side * (sign * 0.45f);
            else // wrap round behind the target
                goal = (s == Side::Left ? chestTarget : hipTarget) + dir * 0.22f + side * (sign * 0.05f);
            TwoBoneResult ik = armTo(ch, s, goal, side * sign - Vec3(0, 0.5f, 0), 0.99f);
            m.drive(l.upper, mTween.at(l.upper, ik.upperLocal, t), k);
            m.drive(l.lower, ik.lowerLocal, k);
        }
        m.holdPose(mTween.start(), legsMask() | spineMask(), p.get("Leg and torso stiffness"));
    }

private:
    bool mEngaged = false;
    float mT = 0;
    Tween mTween;
};

std::vector<ParamDef> balanceParams()
{
    return {pFloat("Centre of mass offset X", -1, 1, 0.0f, "Shifts the balance point along world X."),
            pFloat("Centre of mass offset Z", -1, 1, 0.0f, "Shifts the balance point along world Z."),
            pFloat("Pitch offset", -1, 1, 0.0f, "Shifts the balance point forwards or backwards."),
            pFloat("Pelvis height", 0, 1, 1.0f, "0 balances with bent knees, 1 with straight legs."),
            pBool("Use arms", true),
            pFloat("Balance threshold", 0, 1, 0.15f, "Imbalance tolerated before the character starts stepping.")};
}

} // namespace

void reg::balance(std::vector<BehaviourInfo> &out)
{
    using C = BehaviourCategory;
    out.push_back({"Balance", C::WholeBody, true,
                   "With feet on the ground and roughly upright, keeps balanced; steps if pushed too far.",
                   balanceParams(), make<Balance>()});
    auto props = balanceParams();
    props.push_back(pObjects("Props", "Objects being carried, counted into the balance."));
    out.push_back({"Balance With Props", C::WholeBody, true, "Balance that accounts for carried objects.", props,
                   make<BalanceWithProps>()});
    out.push_back({"Stagger",
                   C::WholeBody,
                   true,
                   "When off balance, takes protective steps and uses the arms to stay up.",
                   {pBool("Apply arms windmill", true), pBool("Stagger squarely", false),
                    pBool("Predict ground height", true), pFloat("Ground height", -100, 100, 0.0f),
                    pFloat("Ground Size", -100, 100, 0.8f), pInt("Maximum steps", 1, 20, 5),
                    pFloat("Arms speed", 0, 1, 0.8f), pFloat("Arms strength", 0, 1, 0.6f)},
                   make<Stagger>()});
    out.push_back({"Jump",
                   C::WholeBody,
                   true,
                   "With feet on the ground, jumps and tries to land on its feet.",
                   {pFloat("Strength", 0, 1, 0.4f), pFloat("Jump timing", 0, 1, 0.3f)},
                   make<Jump>()});
    out.push_back({"Jump And Dive",
                   C::WholeBody,
                   true,
                   "Moving forwards with feet on the ground, dives forwards and lands horizontally.",
                   {pFloat("Strength", 0, 1, 0.5f), pFloat("Jump timing", 0, 1, 0.75f)},
                   make<JumpAndDive>()});
    out.push_back({"Land And Crouch",
                   C::WholeBody,
                   true,
                   "Airborne and upright: braces for landing, crouches on impact, catches itself if it topples.",
                   {pFloat("Legs strength", 0, 1, 0.5f), pFloat("Arms urgency", 0, 1, 0.8f),
                    pFloat("Ground height", -100, 100, 0.0f), pFloat("Ground Size", -100, 100, 0.8f)},
                   make<LandAndCrouch>()});
    out.push_back({"Tackle",
                   C::WholeBody,
                   true,
                   "Running into a target within arm's reach, wraps the arms round it.",
                   {pFloat("Arms strength", 0, 1, 0.8f), pFloat("Arms speed", 0, 1, 0.5f),
                    pFloat("Leg and torso stiffness", 0, 1, 0.5f), pBool("Predict ground height", true),
                    pFloat("Ground height", -100, 100, 0.0f), pFloat("Ground Size", -100, 100, 0.8f),
                    pFloat("Reach forward duration", 0, 1000, 0.05f), pFloat("Widen arms duration", 0, 1000, 0.0f),
                    pObjects("Upper spine target"), pObjects("Pelvis target")},
                   make<Tackle>()});
}

} // namespace rd
