#include "behaviours/Reflexes.h"

#include "behaviours/Motor.h"
#include "character/StandardCharacter.h"

#include <cmath>

namespace rd {

using namespace control;

namespace {

constexpr Part kSensed[3] = {Part::Head, Part::UpperSpine, Part::Pelvis};
// How much a predicted hit of each sensed part matters; landing on the backside is less alarming.
constexpr float kImpactWeight[3] = {1.0f, 1.0f, 0.7f};
// A conscious body is never quite as limp as its resting tone, and tenses hard when threatened.
constexpr float kAlert = 0.1f;
// How much of the reflexes remains when no behaviour is running.
constexpr float kPassive = 0.15f;
// Bracing for a hit: tensing raises stiffness a few times over resting, nowhere near the most the
// muscles can do, so a falling body still bends where it is hit instead of going over like a plank.
constexpr float kBrace = 0.18f;
// Relaxed muscle and tendon resist only a fraction of the weight they carry, so a limp limb
// gives under it; with muscle tone at its default.
constexpr float kRestHold = 0.3f;
constexpr float kDefaultTone = 0.08f;
// How far from straight towards the middle of each joint's range its passive tissue settles.
constexpr float kRestFromRange = 0.4f;

float approach(float current, float target, float riseTime, float fallTime, float dt)
{
    float tau = target > current ? riseTime : fallTime;
    return current + (target - current) * (1.0f - std::exp(-dt / tau));
}

Quat lookRotation(Vec3 forward, Vec3 up)
{
    Vec3 x = up.Cross(forward).NormalizedOr(Vec3::sAxisX());
    Vec3 y = forward.Cross(x);
    return Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(forward, 0), Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
}

void set(SimCharacter &ch, Part p, Quat target, float stiffness, float damping)
{
    JointDrive &d = ch.drives()[idx(p)];
    d.target = target.Normalized();
    d.stiffness = stiffness;
    d.damping = damping;
    d.level = 0;
}

} // namespace

void Reflexes::reset(uint32_t seed)
{
    Rng r(uint64_t(seed) * 0x9E3779B97F4A7C15ull + 1);
    mLatency = 0.085f + 0.04f * r.uniform();
    mCurlGain = 0.8f + 0.4f * r.uniform();
    mSpread = 0.12f + 0.12f * r.uniform();
    mArmLag = 0.05f + 0.15f * r.uniform();
    mLeadArm = r.uniform() < 0.5f ? 0 : 1;
    mBreathPeriod = 3.4f + 1.4f * r.uniform();
    mDaze = 0.6f + 0.9f * r.uniform();
    mEffort.seed(r.next());
    for (int i = 0; i < 4; ++i)
        mNoise[i].seed(r.next());
    for (int i = 0; i < 5; ++i)
        mIdle[i].seed(r.next());
    mTime = 0;
    mHistory.clear();
    mThreat = mImpact = mUnsupported = mEngagement = mStartle = mHabituation = 0;
    mHaveLast = false;
    mHandLoad[0] = mHandLoad[1] = 0;
    mHaveImpact = false;
    mTimeToImpact = 1e9f;
    mGoals = mActive = ReflexGoals{};
    mFreeLeg = -1;
    mRest = mDown = mDownFor = mRouse = mHeave = mStuck = 0;
    mRollSide = -1;
}

Reflexes::Idle Reflexes::idle() const
{
    Idle i;
    float calm = 1.0f - smoothstep(mThreat / 0.3f);
    i.sway = Vec3(mIdle[0].sample(mTime * 0.4f), 0, mIdle[1].sample(mTime * 0.33f)) * (0.012f * calm);
    // Settles on one leg for a while rather than drifting evenly between them.
    i.weight = std::clamp(mIdle[2].sample(mTime * 0.09f) * 2.5f, -1.0f, 1.0f) * calm;
    i.breath = std::sin(2.0f * kPi * mTime / mBreathPeriod);
    return i;
}

void Reflexes::ask(const ReflexGoals &g)
{
    mGoals.protect = std::max(mGoals.protect, g.protect);
    mGoals.armsApart = std::max(mGoals.armsApart, g.armsApart);
    mGoals.armsSpeed = std::max(mGoals.armsSpeed, g.armsSpeed);
    mGoals.armsStrength = std::max(mGoals.armsStrength, g.armsStrength);
    if (g.stoop > mGoals.stoop) {
        mGoals.stoop = g.stoop;
        mGoals.stoopYaw = g.stoopYaw;
    }
    mGoals.squat = std::max(mGoals.squat, g.squat);
    if (g.freeLeg >= 0)
        mGoals.freeLeg = g.freeLeg;
    mGoals.recover = std::max(mGoals.recover, g.recover);
}

Reflexes::Sensed Reflexes::sense(const SimCharacter &ch) const
{
    Sensed s;
    s.time = mTime;
    for (int i = 0; i < 3; ++i) {
        s.pos[i] = ch.centreOfMass(kSensed[i]);
        s.vel[i] = ch.velocity(kSensed[i]);
    }
    s.trunkSpin = ch.angularVelocity(Part::UpperSpine);
    s.com = ch.centreOfMass();
    s.comVel = ch.centreOfMassVelocity();
    int feet = 0;
    for (Side side : {Side::Left, Side::Right})
        if (ch.footOnGround(side)) {
            s.pivot += soleCentre(ch, side);
            ++feet;
        }
    if (feet)
        s.pivot /= float(feet);
    s.footing = 0.5f * float(feet);
    s.tilt = trunkTilt(ch);
    s.support = s.footing * smoothstep((0.9f - s.tilt) / 0.5f);
    s.contacts = ch.contactsWithEnvironment();
    return s;
}

const Reflexes::Sensed &Reflexes::perceived() const
{
    for (auto it = mHistory.rbegin(); it != mHistory.rend(); ++it)
        if (it->time <= mTime - mLatency)
            return *it;
    return mHistory.front();
}

float Reflexes::predictImpact(const SimCharacter &ch, PhysicsWorld &world, const Sensed &s)
{
    constexpr int kSteps = 15;
    constexpr float kStep = 0.06f, kHorizon = kSteps * kStep, kRadius = 0.1f;
    const Vec3 gravity = world.gravity();

    // While the feet are planted the body topples about them like an inverted pendulum, which
    // speeds up long before the body itself is moving fast.
    float pendulum = s.footing * smoothstep((1.2f - s.tilt) / 0.5f);
    Quat turn[kSteps + 1];
    turn[0] = Quat::sIdentity();
    if (pendulum > 0.0f) {
        Vec3 r0 = s.com - s.pivot;
        float lenSq = std::max(r0.LengthSq(), 0.05f);
        Vec3 omega = r0.Cross(s.comVel) / lenSq;
        Quat q = Quat::sIdentity();
        constexpr int kSub = 3;
        const float h = kStep / kSub;
        for (int k = 1; k <= kSteps; ++k) {
            for (int j = 0; j < kSub; ++j) {
                omega += (q * r0).Cross(gravity) / lenSq * h;
                q = (fromRotationVector(omega * h) * q).Normalized();
            }
            turn[k] = q;
        }
    }
    // Free of the ground the body falls; resting on other parts it goes where it is moving.
    int feetDown = int(s.footing * 2.0f + 0.5f);
    Vec3 g = gravity * (1.0f - clamp01(float(s.contacts - feetDown) / 3.0f));

    float best = 0;
    for (int i = 0; i < 3; ++i) {
        if (ch.contact(kSensed[i]).touchingEnvironment)
            continue;
        Vec3 path[kSteps + 1];
        for (int k = 0; k <= kSteps; ++k) {
            float t = k * kStep;
            Vec3 flying = s.pos[i] + s.vel[i] * t + g * (0.5f * t * t);
            Vec3 toppling = s.pivot + turn[k] * (s.pos[i] - s.pivot);
            path[k] = pendulum > 0.0f ? toppling * pendulum + flying * (1.0f - pendulum) : flying;
        }
        for (int k = 0; k < kSteps; ++k) {
            Vec3 a = path[k], b = path[k + 1];
            Vec3 seg = b - a;
            float len = seg.Length();
            if (len < 1e-5f)
                continue;
            Vec3 dir = seg / len;
            Vec3 hit, normal;
            if (!world.castSegment(a, b + dir * kRadius, ch.owner(), hit, normal))
                continue;
            float tti = (k + std::max(0.0f, (hit - a).Length() - kRadius) / len) * kStep;
            Vec3 vHit = seg / kStep;
            float speed = std::max(0.0f, -vHit.Dot(normal));
            // Bumps from close to the surface, like settling on the ground, do no harm.
            float drop = smoothstep(((s.pos[i] - hit).Dot(normal) - 0.25f) / 0.35f);
            float threat = kImpactWeight[i] * drop * clamp01((speed - 0.8f) / 1.8f) * (1.0f - smoothstep(tti / kHorizon));
            if (threat > best) {
                best = threat;
                float follow = mHaveImpact ? 0.25f : 1.0f;
                mImpactPoint = mImpactPoint + (hit - mImpactPoint) * follow;
                mImpactNormal = (mImpactNormal + (normal - mImpactNormal) * follow).NormalizedOr(Vec3::sAxisY());
                mApproach = vHit.NormalizedOr(-normal);
                mTimeToImpact = tti;
                mHaveImpact = true;
            }
            break;
        }
    }
    return best;
}

void Reflexes::update(SimCharacter &ch, PhysicsWorld &world, float tone, bool engaged, float dt)
{
    mTime += dt;
    mActive = mGoals;
    mGoals = ReflexGoals{};
    if (mActive.freeLeg < 0)
        mFreeLeg = -1;
    mHistory.push_back(sense(ch));
    while (mHistory.size() > 2 && mHistory[1].time <= mTime - mLatency)
        mHistory.pop_front();
    const Sensed &s = perceived();
    // Nothing is perceived until the first sample taken after a physics step comes through, as
    // the one taken at reset has no contacts yet.
    bool awake = s.time > dt * 1.5f;

    mImpact = approach(mImpact, awake ? predictImpact(ch, world, s) : 0.0f, 0.04f, 0.3f, dt);

    float spin = smoothstep((s.trunkSpin.Length() - 1.0f) / 4.0f);
    float rush = smoothstep((s.comVel.Length() - 1.0f) / 3.0f) * (1.0f - s.support);
    float raw = awake ? 1.0f - (1.0f - mImpact) * (1.0f - spin) * (1.0f - rush) : 0.0f;
    mThreat = approach(mThreat, raw, 0.05f, 0.6f, dt);
    mUnsupported = approach(mUnsupported, awake ? 1.0f - s.support : 0.0f, 0.08f, 0.2f, dt);
    // A jolt sets off a flinch that peaks fast and dies away; each one leaves the next weaker.
    float jolt = awake ? std::min(1.0f, surprise(s, dt) * (1.0f - 0.7f * mHabituation) * startleGain * 1.6f) : 0.0f;
    mStartle = std::max(jolt, approach(mStartle, 0.0f, 0.45f, 0.45f, dt));
    mHabituation = approach(mHabituation, std::min(1.0f, mStartle * 2.0f), 0.2f, 4.0f, dt);
    for (Side side : {Side::Left, Side::Right}) {
        Limb l = armOf(side);
        bool loaded = ch.contact(l.end).touchingEnvironment || ch.contact(l.lower).touchingEnvironment;
        float &load = mHandLoad[side == Side::Left ? 0 : 1];
        load = approach(load, loaded ? 1.0f : 0.0f, 0.3f, 0.3f, dt);
    }

    static const Pose relaxed = relaxedStandingPose();
    float braced = tone + kAlert + kBrace * mThreat;
    float damping = 1.0f + mThreat;
    for (int i = 1; i < kNumParts; ++i)
        set(ch, Part(i), relaxed.local[i], braced, damping);

    driveTrunkAndLegs(ch, tone);
    driveArms(ch, tone);
    driveHead(ch, s, tone);
    driveStartle(ch, tone);

    mEngagement = approach(mEngagement, engaged ? 1.0f : 0.0f, 0.15f, 0.4f, dt);
    relax(ch, s, tone, dt);
    driveRecovery(ch, s, dt);
}

void Reflexes::driveRecovery(SimCharacter &ch, const Sensed &s, float dt)
{
    // Down is the trunk lying over, whatever is touching the ground; on hands and knees is still down.
    float down = smoothstep((s.tilt - 0.9f) / 0.4f) * (1.0f - s.support);
    mDown = approach(mDown, down, 0.2f, 0.2f, dt);
    mDownFor = mDown > 0.5f ? mDownFor + dt : 0.0f;
    // A moment dazed, longer after a harder fall, before the body starts righting itself.
    float wants = mActive.recover * (1.0f - smoothstep(mThreat / 0.5f));
    float ready = mDown > 0.5f ? smoothstep((mDownFor - mDaze - mThreat) / 1.2f) : 0.0f;
    mRouse = approach(mRouse, wants * ready, 0.5f, 0.3f, dt);
    if (mRouse < 0.01f) {
        mRollSide = -1;
        return;
    }
    // It comes in heaves: a push, a breath, another push, each a little different.
    mHeave += dt * 2.0f * kPi * 0.45f * (1.0f + 0.35f * mEffort.sample(mTime * 0.3f));
    float effort = mRouse * lerp(0.3f, 1.0f, smoothstep(0.5f + 0.8f * std::sin(mHeave)));

    const CharacterDef &def = ch.def();
    float size = bodyScale(def);
    Quat chest = ch.rotation(Part::UpperSpine);
    Vec3 front = chest * Vec3::sAxisZ();
    Vec3 left = chest * Vec3::sAxisX();
    Vec3 headward = horizontal(chest * Vec3::sAxisY()).NormalizedOr(horizontal(front));
    float face = front.GetY();
    float ground = 1e9f;
    for (int i = 0; i < kNumParts; ++i)
        ground = std::min(ground, ch.centreOfMass(Part(i)).GetY());
    ground -= 0.04f * size;

    // On the back, the head comes up and the body follows it over onto one side, the shoulders
    // first; face down, the hands and knees come under the body and push it up.
    float onBack = smoothstep((face + 0.1f) / 0.6f);
    float faceDown = smoothstep((-face - 0.1f) / 0.3f);
    if (mRollSide < 0 || onBack < 0.2f) {
        mRollSide = left.GetY() < -0.15f ? 0 : left.GetY() > 0.15f ? 1 : mLeadArm;
        mStuck = 0;
    }
    // Getting nowhere rolling one way, it tries the other.
    mStuck = face > 0.5f ? mStuck + dt * effort : 0.0f;
    if (mStuck > 3.5f) {
        mRollSide = 1 - mRollSide;
        mStuck = 0;
    }
    float sgn = mRollSide == 0 ? 1.0f : -1.0f;
    Vec3 rollDir = horizontal(left * sgn + front * (1.0f - std::max(face, 0.0f))).NormalizedOr(headward);

    auto drive = [&](Part p, Quat q, float k, float w) {
        if (w <= 0.0f)
            return;
        JointDrive &d = ch.drives()[idx(p)];
        d.target = slerp(d.target, q, w).Normalized();
        d.stiffness = lerp(d.stiffness, k, w);
        d.damping = lerp(d.damping, 1.0f, w);
    };
    const Vec3 X = Vec3::sAxisX(), Y = Vec3::sAxisY(), Z = Vec3::sAxisZ();
    // A hand on its way somewhere goes over the top, not dragged along the ground.
    auto arc = [&](Vec3 from, Vec3 to, float height) {
        return height * size * clamp01(horizontal(to - from).Length() / (0.2f * size));
    };

    float roll = onBack * effort;
    if (roll > 0.0f) {
        for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine}) {
            const JointDef &j = def.part(p).joint;
            float twist = sgn > 0 ? j.twistMax : -j.twistMin;
            drive(p, Quat::sRotation(Y, sgn * 0.9f * twist) * Quat::sRotation(X, 0.3f), 0.6f, roll);
        }
        Quat nod = Quat::sRotation(Y, sgn * 0.35f) * Quat::sRotation(X, 0.3f);
        drive(Part::Neck, nod, 0.45f, roll);
        drive(Part::Head, nod, 0.45f, roll);
        for (Side side : {Side::Left, Side::Right}) {
            bool under = (side == Side::Left) == (mRollSide == 0);
            Limb a = armOf(side);
            Limb g = legOf(side);
            Vec3 shoulder = ch.pivot(a.upper);
            Vec3 target;
            if (under)
                // Out of the way above the head, so the body rolls over it rather than onto it.
                target = shoulder + headward * (0.35f * size) + rollDir * (0.2f * size);
            else
                // Across the body to the ground beyond, pulling the shoulders round.
                target = ch.pivot(armOf(mRollSide == 0 ? Side::Left : Side::Right).upper) + rollDir * (0.25f * size) +
                         headward * (0.1f * size);
            target.SetY(ground + 0.05f * size + arc(ch.centreOfMass(a.end), target, 0.25f));
            TwoBoneResult ik = armTo(ch, side, target, -headward + Vec3(0, 0.3f, 0), 0.95f);
            float k = under ? 0.3f : 0.6f;
            drive(a.upper, ik.upperLocal, k, roll);
            drive(a.lower, ik.lowerLocal, k * 0.8f, roll);
            // The top knee comes up and over, the foot pushing off to bring the hips round.
            float s2 = side == Side::Left ? 1.0f : -1.0f;
            if (under) {
                drive(g.upper, Quat::sRotation(X, -0.4f), 0.2f, roll);
                drive(g.lower, Quat::sRotation(X, 0.6f), 0.2f, roll);
            } else {
                drive(g.upper, Quat::sRotation(Z, -s2 * 0.35f) * Quat::sRotation(X, -1.0f), 0.45f, roll);
                drive(g.lower, Quat::sRotation(X, 1.5f), 0.35f, roll);
            }
        }
    }

    float push = faceDown * effort;
    if (push > 0.0f) {
        // The knees draw in under the hips as the arms press, all the way once the chest is up.
        float chestUp = ch.centreOfMass(Part::UpperSpine).GetY() - ground;
        float tuck = push * lerp(0.6f, 1.0f, smoothstep((chestUp - 0.18f * size) / (0.15f * size)));
        for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
            drive(p, Quat::sIdentity(), 0.7f, push);
        Quat lift = Quat::sRotation(X, -0.25f);
        drive(Part::Neck, lift, 0.4f, push);
        drive(Part::Head, lift, 0.4f, push);
        for (Side side : {Side::Left, Side::Right}) {
            Limb a = armOf(side);
            Limb g = legOf(side);
            float out = side == Side::Left ? 1.0f : -1.0f;
            Vec3 shoulder = ch.pivot(a.upper);
            Vec3 lateral = horizontal(left * out).NormalizedOr(left * out);
            // Hands planted under the shoulders and pressed down, so the arms straighten.
            Vec3 target = shoulder + lateral * (0.12f * size) + headward * (0.05f * size);
            // Lifted and placed first, then pressed until the arm is straight.
            float off = clamp01(horizontal(ch.centreOfMass(a.end) - target).Length() / (0.15f * size));
            float armLength = (ch.pivot(a.lower) - shoulder).Length() + (ch.pivot(a.end) - ch.pivot(a.lower)).Length();
            target.SetY(lerp(ground + arc(ch.centreOfMass(a.end), target, 0.12f), shoulder.GetY() - armLength,
                             effort * (1.0f - off)));
            TwoBoneResult ik = armTo(ch, side, target, -headward + lateral * 0.5f, 0.99f);
            drive(a.upper, ik.upperLocal, 1.6f, push);
            drive(a.lower, ik.lowerLocal, 2.0f, push);
            drive(a.shoulderOrHip, Quat::sIdentity(), 0.6f, push);
            drive(g.upper, Quat::sRotation(X, -1.35f), 0.7f, tuck);
            drive(g.lower, Quat::sRotation(X, 1.7f), 0.6f, tuck);
            drive(g.end, Quat::sIdentity(), 0.3f, push);
        }
    }
}

void Reflexes::relax(SimCharacter &ch, const Sensed &s, float tone, float dt)
{
    const CharacterDef &def = ch.def();
    if (mBodyOf != &def) {
        mBodyOf = &def;
        for (int i = 1; i < kNumParts; ++i) {
            const PartDef &p = def.parts[i];
            const JointDef &j = p.joint;
            Vec3 cross = j.twistAxis.Cross(j.planeAxis);
            Quat c2 = Mat44(Vec4(j.twistAxis, 0), Vec4(j.planeAxis, 0), Vec4(cross, 0), Vec4(0, 0, 0, 1))
                          .GetQuaternion()
                          .Normalized();
            Quat c1 = (j.parentFrameOffset * c2).Normalized();
            Quat middle = Quat::sRotation(Vec3::sAxisY(), 0.5f * (j.swingYMin + j.swingYMax)) *
                          Quat::sRotation(Vec3::sAxisZ(), 0.5f * (j.swingZMin + j.swingZMax)) *
                          Quat::sRotation(Vec3::sAxisX(), 0.5f * (j.twistMin + j.twistMax));
            mEquilibrium[i] = slerp(Quat::sIdentity(), (c1 * middle * c2.Conjugated()).Normalized(), kRestFromRange);

            float moment = 0.0f;
            for (int k = 0; k < kNumParts; ++k) {
                int a = k;
                while (a >= 0 && a != i)
                    a = def.parts[a].parent;
                if (a == i)
                    moment += def.parts[k].mass * (ch.centreOfMass(Part(k)) - ch.pivot(Part(i))).Length();
            }
            float perUnit = j.maxTorque * j.springiness * 6.0f;
            mHold[i] = perUnit > 0.0f ? moment * 9.81f / perUnit : 0.0f;
        }
    }

    // Down on the ground with nothing coming, a conscious body lets go of holding itself up.
    bool trunkDown = false;
    for (Part p : {Part::Pelvis, Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine, Part::Head})
        trunkDown |= ch.contact(p).touchingEnvironment;
    float lying = trunkDown ? (1.0f - s.support) * (1.0f - smoothstep((s.comVel.Length() - 0.5f) / 1.0f)) : 0.0f;
    mRest = approach(mRest, lying * (1.0f - smoothstep(mThreat / 0.4f)), 0.5f, 0.1f, dt);

    // Left to itself, with no behaviour running, the character is close to a limp ragdoll.
    float limp = std::max(1.0f - lerp(kPassive, 1.0f, mEngagement), mRest);
    if (limp <= 0.0f)
        return;
    float hold = kRestHold * tone / kDefaultTone;
    for (int i = 1; i < kNumParts; ++i) {
        float w = limp;
        if (Part(i) == Part::Neck || Part(i) == Part::Head)
            w *= 0.7f;
        JointDrive &d = ch.drives()[i];
        d.target = slerp(d.target, mEquilibrium[i], w);
        d.stiffness = lerp(d.stiffness, hold * mHold[i], w);
        d.damping = lerp(d.damping, 1.0f, w);
    }
}

float Reflexes::surprise(const Sensed &s, float dt)
{
    if (!mHaveLast) {
        mLastVel = s.comVel;
        mLastSpin = s.trunkSpin;
        mHaveLast = true;
    }
    // Shoves and sudden spins; the steady pull of falling is no surprise, only losing the ground.
    Vec3 accel = horizontal(s.comVel - mLastVel) / dt;
    float spinAccel = (s.trunkSpin - mLastSpin).Length() / dt;
    mLastVel = s.comVel;
    mLastSpin = s.trunkSpin;
    return std::max(smoothstep((accel.Length() - 3.0f) / 6.0f), smoothstep((spinAccel - 15.0f) / 40.0f));
}

void Reflexes::driveStartle(SimCharacter &ch, float tone)
{
    if (mStartle < 0.01f)
        return;
    float s = mStartle;
    // Arms up and in with the elbows bent, the lead arm further; head ducked, trunk and knees
    // giving a little; everything tensed.
    for (Side side : {Side::Left, Side::Right}) {
        Limb l = armOf(side);
        bool left = side == Side::Left;
        float share = int(side) == mLeadArm ? 1.0f : 0.75f;
        Quat shoulder = Quat::sRotation(Vec3::sAxisZ(), 0.45f * share) * Quat::sRotation(Vec3::sAxisX(), -0.5f * share);
        if (!left)
            shoulder = mirrorQuat(shoulder);
        float w = std::min(1.0f, 1.5f * s) * share;
        JointDrive &u = ch.drives()[idx(l.upper)];
        JointDrive &f = ch.drives()[idx(l.lower)];
        set(ch, l.upper, slerp(u.target, shoulder, w), std::max(u.stiffness, tone + 1.2f * w), u.damping);
        set(ch, l.lower, slerp(f.target, Quat::sRotation(-Vec3::sAxisX(), 1.2f), w), std::max(f.stiffness, tone + 1.0f * w),
            f.damping);
    }
    for (Part p : {Part::Neck, Part::Head}) {
        JointDrive &d = ch.drives()[idx(p)];
        set(ch, p, Quat::sRotation(Vec3::sAxisX(), 0.25f * s) * d.target, d.stiffness + 0.4f * s, d.damping);
    }
    for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine}) {
        JointDrive &d = ch.drives()[idx(p)];
        set(ch, p, Quat::sRotation(Vec3::sAxisX(), 0.08f * s) * d.target, d.stiffness + 0.4f * s, d.damping);
    }
    for (Side side : {Side::Left, Side::Right}) {
        JointDrive &d = ch.drives()[idx(legOf(side).lower)];
        d.stiffness += 0.3f * s;
    }
}

void Reflexes::driveHead(SimCharacter &ch, const Sensed &s, float tone)
{
    Quat chest = ch.rotation(Part::UpperSpine);
    Vec3 chestFwd = horizontal(chest * Vec3::sAxisZ()).NormalizedOr(ch.forward());
    Vec3 gaze = chestFwd;

    Vec3 motion = horizontal(s.comVel);
    float speed = motion.Length();
    if (speed > 0.3f) {
        Vec3 m = motion / speed;
        float w = clamp01((speed - 0.3f) / 1.5f) * clamp01(m.Dot(chestFwd) + 0.3f);
        gaze = (gaze * (1.0f - w) + m * w).NormalizedOr(chestFwd);
    }
    // At ease the eyes wander.
    float calm = 1.0f - smoothstep(mThreat / 0.3f);
    float wander = mIdle[3].sample(mTime * 0.25f) * 0.7f * calm;
    gaze = Quat::sRotation(Vec3::sAxisY(), wander) * gaze;
    float pitch = (mIdle[4].sample(mTime * 0.2f) * 0.1f - 0.05f) * calm;
    if (mHaveImpact && mImpact > 0.01f) {
        Vec3 toImpact = mImpactPoint - ch.centreOfMass(Part::Head);
        Vec3 flat = horizontal(toImpact);
        float w = mImpact * 0.7f * clamp01(flat.NormalizedOr(chestFwd).Dot(chestFwd) + 0.2f);
        gaze = (gaze * (1.0f - w) + flat.NormalizedOr(gaze) * w).NormalizedOr(chestFwd);
        pitch += w * std::atan2(toImpact.GetY(), std::max(flat.Length(), 0.05f));
    }
    pitch = std::clamp(pitch, -0.6f, 0.3f);
    Vec3 forward = gaze * std::cos(pitch) + Vec3::sAxisY() * std::sin(pitch);

    Vec3 rel = toRotationVector(chest.Conjugated() * lookRotation(forward, Vec3::sAxisY()));
    float angle = rel.Length();
    if (angle > 1.2f)
        rel *= 1.2f / angle;
    // Face down, there is no lifting the head to look ahead; it turns aside off the ground.
    float prone = smoothstep((-(chest * Vec3::sAxisZ()).GetY() - 0.4f) / 0.4f);
    if (prone > 0.0f) {
        Quat aside = Quat::sRotation(Vec3::sAxisY(), (mLeadArm == 0 ? 1.0f : -1.0f) * 1.0f) *
                     Quat::sRotation(Vec3::sAxisX(), -0.35f);
        rel = toRotationVector(slerp(fromRotationVector(rel), aside, prone));
    }
    Quat half = fromRotationVector(rel * 0.5f);
    float k = tone + kAlert + 0.12f * s.support + 0.6f * mThreat;
    set(ch, Part::Neck, half, k, 1.0f + mThreat);
    set(ch, Part::Head, half, k, 1.0f + mThreat);
}

void Reflexes::driveArms(SimCharacter &ch, float tone)
{
    static const Pose relaxed = relaxedStandingPose();
    Vec3 approachFlat = horizontal(mApproach).NormalizedOr(ch.forward());
    Vec3 lateral = Vec3::sAxisY().Cross(approachFlat).Normalized();
    Vec3 leftOfBody = (ch.pivot(Part::LeftUpperArm) - ch.pivot(Part::RightUpperArm)).NormalizedOr(lateral);
    if (lateral.Dot(leftOfBody) < 0)
        lateral = -lateral;

    // Anyone reaches out a little for a hard fall; a behaviour asking for protection makes the
    // arms go sooner and further.
    float protect = std::max(0.6f, mActive.protect);
    float gain = (1.2f + 1.4f * protect) * (mActive.armsSpeed >= 0 ? lerp(0.7f, 1.3f, mActive.armsSpeed) : 1.0f);
    float lag = mArmLag * (mActive.armsSpeed >= 0 ? 1.0f - 0.7f * mActive.armsSpeed : 1.0f);
    float spread = mActive.armsApart >= 0 ? 0.08f + 0.3f * mActive.armsApart : mSpread;
    float strength = mActive.armsStrength >= 0 ? lerp(0.5f, 1.5f, mActive.armsStrength) : 1.0f;

    for (Side side : {Side::Left, Side::Right}) {
        int si = side == Side::Left ? 0 : 1;
        Limb l = armOf(side);
        float sign = side == Side::Left ? 1.0f : -1.0f;
        float urge = mHaveImpact ? mImpact - (si == mLeadArm ? 0.0f : lag) : 0.0f;
        float w = smoothstep(urge * gain);
        float give = 1.0f - 0.65f * mHandLoad[si];
        float k = (tone + kAlert + 0.45f * mThreat + (0.2f + 0.7f * mImpact) * w * strength) * give;
        // A loaded arm yields slowly and soaks up the landing rather than springing back.
        float damping = (1.0f + mThreat) * (1.0f + 1.5f * mHandLoad[si]);
        if (w <= 0.0f)
            continue;

        Vec3 shoulder = ch.pivot(l.upper);
        Vec3 wobble = Vec3(mNoise[si * 2].sample(mTime * 1.3f), mNoise[si * 2 + 1].sample(mTime * 1.3f),
                           mNoise[3 - si].sample(mTime * 1.1f + 5.0f)) *
                      (0.07f * mThreat);
        Vec3 target = mImpactPoint + mImpactNormal * 0.05f + lateral * (sign * spread) + wobble;
        Vec3 reach = target - shoulder;
        if (reach.Length() > 0.62f)
            target = shoulder + reach.Normalized() * 0.62f;
        Vec3 pole = -approachFlat + Vec3(0, 0.3f, 0) + lateral * (sign * 0.8f);
        TwoBoneResult ik = armTo(ch, side, target, pole, 0.97f);
        set(ch, l.upper, slerp(relaxed.local[idx(l.upper)], ik.upperLocal, w), k, damping);
        set(ch, l.lower, slerp(relaxed.local[idx(l.lower)], ik.lowerLocal, w), k * 0.9f, damping);
        set(ch, l.shoulderOrHip, Quat::sIdentity(), k * 0.5f, damping);
    }
}

void Reflexes::driveTrunkAndLegs(SimCharacter &ch, float tone)
{
    static const Pose relaxed = relaxedStandingPose();
    float curl = mThreat * (0.35f + 0.65f * mUnsupported) * mCurlGain;
    float spineK = tone + kAlert + kBrace * mThreat;
    for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
        set(ch, p, Quat::sRotation(Vec3::sAxisX(), 0.2f * curl), spineK, 1.0f + mThreat);

    float tuck = mThreat * mUnsupported;
    // Going over with the feet still down, the knees give and the body sinks into the fall
    // rather than pivoting stiff-legged about the ankles.
    float buckle = smoothstep((mThreat - 0.3f) / 0.3f) * (1.0f - mUnsupported);
    float legK = tone + kAlert + kBrace * mThreat * (1.0f - 0.6f * buckle);
    for (Side side : {Side::Left, Side::Right}) {
        Limb l = legOf(side);
        float t = std::max(tuck, buckle) *
                  (1.0f + 0.25f * mNoise[side == Side::Left ? 0 : 1].sample(mTime * 0.7f + 11.0f));
        set(ch, l.upper, relaxed.local[idx(l.upper)] * Quat::sRotation(Vec3::sAxisX(), -0.75f * t), legK,
            1.0f + mThreat);
        set(ch, l.lower, relaxed.local[idx(l.lower)] * Quat::sRotation(Vec3::sAxisX(), 1.2f * t), legK,
            1.0f + mThreat);
    }
}

} // namespace rd
