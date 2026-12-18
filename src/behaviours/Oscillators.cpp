#include "behaviours/Motor.h"
#include "behaviours/Oscillators.h"
#include "behaviours/Registry.h"

#include <cmath>

namespace rd {

using namespace control;

void WindmillArms::drive(Muscles &m, float time, float strength, float blend)
{
    const float freq = std::fabs(velocity) * 2.2f;
    const float dir = velocity >= 0 ? 1.0f : -1.0f;
    for (Side s : {Side::Left, Side::Right}) {
        bool left = s == Side::Left;
        float phase = 2.0f * kPi * (freq * time * dir + phaseOffset * 0.5f) + (left ? 0.0f : syncOffset * kPi);
        // Arm circles in the frontal plane around an arm held out sideways.
        float abduct = 1.35f + zxOffset * 0.9f + shoulderAmp * 0.9f * std::sin(phase);
        float flex = -(yxOffset * 0.9f) - shoulderAmp * 0.9f * std::cos(phase);
        Quat shoulder = Quat::sRotation(Vec3::sAxisZ(), abduct) * Quat::sRotation(Vec3::sAxisX(), flex);
        float elbow = elbowBend + elbowAmp * 0.9f * (0.5f + 0.5f * std::sin(phase + 1.2f));
        Quat fore = Quat::sRotation(-Vec3::sAxisX(), elbow);
        if (!left)
            shoulder = mirrorQuat(shoulder);
        Limb l = armOf(s);
        float k = muscle(strength);
        auto write = [&](Part p, Quat q, float stiffness) {
            if (assist)
                m.hold(p, q, stiffness);
            else
                m.drive(p, q, stiffness);
        };
        write(l.upper, slerp(Quat::sIdentity(), shoulder, blend), k);
        write(l.lower, slerp(Quat::sIdentity(), fore, blend), k * 0.8f);
        write(l.shoulderOrHip, Quat::sRotation(Vec3::sAxisZ(), left ? 0.15f : -0.15f), k * 0.6f);
        write(l.end, Quat::sIdentity(), k * 0.3f);
    }
}

namespace {

class ArmsWindmill : public Behaviour {
public:
    void start(BehaviourContext &ctx) override { mTween.capture(ctx.ch); }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        mArms.shoulderAmp = p.get("Shoulder amplitude");
        mArms.elbowAmp = p.get("Elbow amplitude");
        mArms.velocity = p.get("Velocity");
        mArms.syncOffset = p.get("Synchronisation offset");
        mArms.phaseOffset = p.get("Phase offset");
        mArms.yxOffset = p.get("YX plane offset");
        mArms.zxOffset = p.get("ZX plane offset");
        mArms.drive(m, ctx.time, p.get("Strength"), smoothstep(ctx.time / 0.3f));
        m.holdPose(mTween.start(), legsMask() | spineMask(), p.get("Leg and torso stiffness"));
    }

private:
    Tween mTween;
    WindmillArms mArms;
};

class LegsKick : public Behaviour {
public:
    void start(BehaviourContext &ctx) override
    {
        mTween.capture(ctx.ch);
        mNoise.seed(uint32_t(ctx.p.integer("Random number seed")));
    }
    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        float v = p.get("Velocity");
        float freq = std::fabs(v) * 3.0f;
        float dir = v >= 0 ? 1.0f : -1.0f;
        float hipAmp = p.get("Hip amplitude") * 0.9f;
        float kneeAmp = p.get("Knee amplitude") * 1.1f;
        float noise = p.get("Noise level") * 0.3f;
        float k = muscle(p.get("Strength"));
        float blend = smoothstep(ctx.time / 0.25f);
        for (Side s : {Side::Left, Side::Right}) {
            Limb l = legOf(s);
            float phase = 2.0f * kPi * (freq * ctx.time * dir + p.get("Phase offset") * 0.5f) + (s == Side::Left ? 0 : kPi);
            float hip = -0.6f - hipAmp * std::sin(phase);
            float knee = 0.4f + kneeAmp * (0.5f + 0.5f * std::sin(phase - 1.3f * dir));
            Quat n = mNoise.sample(idx(l.upper), ctx.time, noise);
            m.drive(l.upper, slerp(mTween.start().local[idx(l.upper)], n * Quat::sRotation(Vec3::sAxisX(), hip), blend),
                    k);
            m.drive(l.lower, slerp(mTween.start().local[idx(l.lower)], Quat::sRotation(Vec3::sAxisX(), knee), blend),
                    k);
            m.drive(l.end, Quat::sRotation(Vec3::sAxisX(), 0.3f * std::sin(phase)), k * 0.5f);
        }
        m.holdPose(mTween.start(), armsMask(), p.get("Arms stiffness"));
        m.holdPose(mTween.start(), spineMask(), p.get("Torso stiffness"));
    }

private:
    Tween mTween;
    JointNoise mNoise;
};

// Thrashing arms and legs. Each limb runs its own oscillator so the motion never looks
// symmetrical; noise breaks up the rhythm further.
class Writhe : public Behaviour {
public:
    explicit Writhe(bool midAir = false) : mMidAir(midAir) {}

    void start(BehaviourContext &ctx) override
    {
        mTween.capture(ctx.ch);
        mNoise.seed(uint32_t(ctx.p.integer("Random number seed")));
    }

    void update(BehaviourContext &ctx, Muscles &m) override
    {
        const ParamValues &p = ctx.p;
        if (mMidAir && !mStarted) {
            if (!airborne(ctx.ch))
                return;
            mStarted = true;
            mStartTime = ctx.time;
            mTween.capture(ctx.ch);
        }
        float t = ctx.time - mStartTime;
        float amp = p.get("Amplitude");
        float v = mMidAir ? p.get("Speed") : p.get("Velocity");
        float freq = 0.6f + std::fabs(v) * 2.6f;
        float dir = v >= 0 ? 1.0f : -1.0f;
        float phase0 = p.get("Phase offset") * kPi;
        float noise = p.get("Noise level") * 0.4f;
        float k = muscle(p.get("Strength"));
        float blend = smoothstep(t / 0.2f);
        float open = p.flag("Open legs") ? 0.45f : 0.1f;

        auto osc = [&](float rate, float offset) { return std::sin(2.0f * kPi * freq * rate * t * dir + phase0 + offset); };

        for (Side s : {Side::Left, Side::Right}) {
            bool left = s == Side::Left;
            float o = left ? 0.0f : 2.1f;
            Limb a = armOf(s);
            Quat shoulder = Quat::sRotation(Vec3::sAxisZ(), 0.6f + amp * 0.9f * osc(1.0f, o)) *
                            Quat::sRotation(Vec3::sAxisX(), -0.5f - amp * 1.1f * osc(0.83f, o + 1.0f));
            Quat elbow = Quat::sRotation(-Vec3::sAxisX(), 0.8f + amp * 0.8f * osc(1.21f, o + 2.0f));
            if (!left)
                shoulder = mirrorQuat(shoulder);
            Quat n = mNoise.sample(idx(a.upper), t, noise);
            m.drive(a.upper, slerp(mTween.start().local[idx(a.upper)], n * shoulder, blend), k);
            m.drive(a.lower, slerp(mTween.start().local[idx(a.lower)], elbow, blend), k * 0.9f);

            Limb l = legOf(s);
            float lo = left ? 1.3f : 3.9f;
            Quat hip = Quat::sRotation(Vec3::sAxisX(), -0.55f - amp * 0.8f * osc(0.92f, lo)) *
                       Quat::sRotation(Vec3::sAxisZ(), open + amp * 0.2f * osc(0.7f, lo + 0.5f));
            Quat knee = Quat::sRotation(Vec3::sAxisX(), 0.9f + amp * 0.8f * osc(1.1f, lo + 1.7f));
            if (!left)
                hip = mirrorQuat(hip);
            Quat nl = mNoise.sample(idx(l.upper), t, noise);
            m.drive(l.upper, slerp(mTween.start().local[idx(l.upper)], nl * hip, blend), k);
            m.drive(l.lower, slerp(mTween.start().local[idx(l.lower)], knee, blend), k);
        }

        float torso = 0.45f;
        float arch = mMidAir ? -p.get("Back arch") * 0.25f : 0.0f;
        float twist = 0.25f * amp * osc(0.5f, 0.7f);
        for (Part sp : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
            m.drive(sp, Quat::sRotation(Vec3::sAxisY(), twist * 0.33f) * Quat::sRotation(Vec3::sAxisX(), arch), torso);
        float headTurn = mMidAir ? p.get("Head turn") : 0.3f;
        m.drive(Part::Neck, Quat::sRotation(Vec3::sAxisY(), headTurn * 0.6f * osc(0.4f, 0.2f)), 0.4f);
        m.drive(Part::Head, Quat::sRotation(Vec3::sAxisX(), arch), 0.4f);
    }

private:
    bool mMidAir;
    bool mStarted = false;
    float mStartTime = 0.0f;
    Tween mTween;
    JointNoise mNoise;
};

class WritheInMidAir : public Writhe {
public:
    WritheInMidAir() : Writhe(true) {}
};

} // namespace

void reg::oscillators(std::vector<BehaviourInfo> &out)
{
    using C = BehaviourCategory;
    out.push_back({"Arms Windmill",
                   C::HandsAndArms,
                   false,
                   "Raises the arms sideways and swings them round in circles.",
                   {pFloat("Shoulder amplitude", 0, 1, 0.6f), pFloat("Elbow amplitude", 0, 1, 0.8f),
                    pFloat("Velocity", -1, 1, 0.8f), pFloat("Synchronisation offset", 0, 1, 0.8f),
                    pFloat("Phase offset", -1, 1, 0.0f), pFloat("Strength", 0, 1, 0.5f),
                    pFloat("YX plane offset", -1, 1, 0.1f), pFloat("ZX plane offset", -1, 1, 0.0f),
                    pFloat("Leg and torso stiffness", 0, 1, 0.5f)},
                   make<ArmsWindmill>()});
    out.push_back({"Legs Kick",
                   C::Legs,
                   false,
                   "Moves the legs in a kicking motion.",
                   {pFloat("Hip amplitude", 0, 1, 0.6f), pFloat("Knee amplitude", 0, 1, 0.6f),
                    pFloat("Velocity", -1, 1, 0.6f), pFloat("Phase offset", -1, 1, 0.0f),
                    pFloat("Strength", 0, 1, 0.5f), pFloat("Arms stiffness", 0, 1, 0.2f),
                    pFloat("Torso stiffness", 0, 1, 0.5f), pFloat("Noise level", 0, 1, 0.5f), pSeed()},
                   make<LegsKick>()});
    out.push_back({"Writhe",
                   C::WholeBody,
                   false,
                   "Thrashes the arms and legs.",
                   {pFloat("Amplitude", 0, 1, 0.6f), pFloat("Velocity", -1, 1, -0.6f), pFloat("Phase offset", -1, 1, 0.2f),
                    pFloat("Strength", 0, 1, 0.6f), pFloat("Noise level", 0, 1, 0.0f), pSeed(), pBool("Open legs", false)},
                   make<Writhe>()});
    out.push_back({"Writhe In Mid-Air",
                   C::WholeBody,
                   true,
                   "While airborne, thrashes the arms and legs.",
                   {pFloat("Amplitude", 0, 1, 0.6f), pFloat("Speed", -1, 1, -0.6f), pFloat("Phase offset", -1, 1, 0.2f),
                    pFloat("Strength", 0, 1, 0.6f), pFloat("Noise level", 0, 1, 0.0f), pSeed(), pBool("Open legs", false),
                    pFloat("Head turn", 0, 1, 0.6f), pFloat("Back arch", 0, 1, 1.0f)},
                   make<WritheInMidAir>()});
}

} // namespace rd
