#include "behaviours/Reflexes.h"

#include "behaviours/Motor.h"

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
    mLoose = restingPose(seed);
    mBreathPeriod = 3.4f + 1.4f * r.uniform();
    for (int i = 0; i < 4; ++i)
        mNoise[i].seed(r.next());
    for (int i = 0; i < 5; ++i)
        mIdle[i].seed(r.next());
    for (int i = 0; i < 4; ++i) {
        mLimbRise[i] = 0.03f + 0.12f * r.uniform();
        mLimbGain[i] = 0.8f + 0.4f * r.uniform();
    }
    mTime = 0;
    mHistory.clear();
    mThreat = mImpact = mUnsupported = mEngagement = mStartle = mHabituation = 0;
    mHaveLast = false;
    mHandLoad[0] = mHandLoad[1] = 0;
    mHaveImpact = false;
    mTimeToImpact = 1e9f;
    mGoals = mActive = ReflexGoals{};
    mFreeLeg = -1;
    mRest = mLet = 0;
    for (float &a : mLimbAlarm)
        a = 0;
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
    mGoals.catching = std::max(mGoals.catching, g.catching);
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
    bool trunkDown = false;
    for (Part p : {Part::Pelvis, Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine, Part::Head})
        trunkDown |= ch.contact(p).touchingEnvironment;
    s.lying = trunkDown ? 1.0f - s.support : 0.0f;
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

    // Spinning and rushing along are signs of falling only while nothing but the feet holds the
    // body up; rolling or sliding along the ground, only a drop still to come is a threat.
    float free = 1.0f - s.lying;
    float spin = smoothstep((s.trunkSpin.Length() - 1.0f) / 4.0f) * free;
    float rush = smoothstep((s.comVel.Length() - 1.0f) / 3.0f) * (1.0f - s.support) * free;
    float raw = awake ? 1.0f - (1.0f - mImpact) * (1.0f - spin) * (1.0f - rush) : 0.0f;
    // Once the body is down, the hit has happened and the bracing for it goes quickly.
    mThreat = approach(mThreat, raw, 0.05f, lerp(0.6f, 0.12f, s.lying), dt);
    for (int i = 0; i < 4; ++i)
        mLimbAlarm[i] = approach(mLimbAlarm[i], mThreat * mLimbGain[i], mLimbRise[i], 0.3f, dt);
    mUnsupported = approach(mUnsupported, awake ? 1.0f - std::max(s.support, s.lying) : 0.0f, 0.08f, 0.2f, dt);
    // A jolt sets off a flinch that peaks fast and dies away; each one leaves the next weaker.
    // Going down or down already, hitting the ground is no surprise: the body is braced for it and
    // only the bumps of landing would set it off, over and over.
    float expected = std::max(smoothstep(mThreat / 0.4f), s.lying);
    float jolt = awake ? std::min(1.0f, surprise(s, dt) * (1.0f - 0.7f * mHabituation) * (1.0f - expected) * startleGain * 1.6f)
                       : 0.0f;
    mStartle = std::max(jolt, approach(mStartle, 0.0f, 0.45f, 0.45f, dt));
    mHabituation = approach(mHabituation, std::min(1.0f, mStartle * 2.0f), 0.2f, 4.0f, dt);
    for (Side side : {Side::Left, Side::Right}) {
        Limb l = armOf(side);
        bool loaded = ch.contact(l.end).touchingEnvironment || ch.contact(l.lower).touchingEnvironment;
        float &load = mHandLoad[side == Side::Left ? 0 : 1];
        load = approach(load, loaded ? 1.0f : 0.0f, 0.3f, 0.3f, dt);
    }

    // Going over with nothing holding the body up, it stops holding its standing shape: whatever
    // no reaction drives hangs as the joints do when let go, and the body lands loose, not straight.
    float gone = smoothstep((mUnsupported - 0.6f) / 0.35f);
    mLet = approach(mLet, smoothstep((mThreat - 0.3f) / 0.35f) * gone, 0.15f, 0.6f, dt);
    static const Pose relaxed = relaxedStandingPose();
    float braced = tone + kAlert + kBrace * mThreat;
    float damping = 1.0f + mThreat;
    for (int i = 1; i < kNumParts; ++i)
        set(ch, Part(i), slerp(relaxed.local[i], mLoose.local[i], mLet), braced, damping);

    driveTrunkAndLegs(ch, tone);
    driveArms(ch, tone);
    if (s.lying > 0.0f) {
        // Down on the ground, an arm stays where it landed rather than being hauled back into a
        // pose through the air.
        Pose now = ch.currentPose();
        for (Side side : {Side::Left, Side::Right}) {
            Limb l = armOf(side);
            for (Part p : {l.shoulderOrHip, l.upper, l.lower, l.end}) {
                JointDrive &d = ch.drives()[idx(p)];
                set(ch, p, slerp(d.target, now.local[idx(p)], s.lying), d.stiffness, d.damping);
            }
        }
    }
    driveHead(ch, s, tone);
    driveStartle(ch, tone);

    mEngagement = approach(mEngagement, engaged ? 1.0f : 0.0f, 0.15f, 0.4f, dt);
    relax(ch, s, tone, dt);
}

void Reflexes::relax(SimCharacter &ch, const Sensed &s, float tone, float dt)
{
    // Down on the ground with nothing coming, a conscious body lets go of holding itself up.
    mRest = approach(mRest, s.lying * (1.0f - smoothstep(mThreat / 0.4f)), 0.2f, 0.1f, dt);

    // Left to itself, with no behaviour running, the character is close to a limp ragdoll, and
    // down on the ground with nothing coming it lets go: the muscles stop working and only the
    // body's tissue holds its joints.
    float limp = std::max(1.0f - lerp(kPassive, 1.0f, mEngagement), mRest);
    if (limp <= 0.0f)
        return;
    for (int i = 1; i < kNumParts; ++i) {
        JointDrive &d = ch.drives()[i];
        d.stiffness *= 1.0f - limp;
        d.damping = lerp(d.damping, 1.0f, limp);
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
    // Going over backwards the chin tucks to keep the head off the ground.
    Vec3 going = horizontal(mHaveImpact ? mApproach : s.comVel);
    float backwards = going.Length() > 1e-3f ? clamp01(-going.Normalized().Dot(chestFwd) * 1.5f) : 0.0f;
    float chinIn = smoothstep((mThreat - 0.2f) / 0.4f) * backwards * (1.0f - s.lying);
    half = Quat::sRotation(Vec3::sAxisX(), 0.35f * chinIn) * slerp(half, Quat::sIdentity(), chinIn);
    float k = tone + kAlert + 0.12f * s.support + 0.6f * mThreat + 0.5f * chinIn;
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
    // A step that will catch the body leaves the hands where they are.
    float impact = mImpact * (1.0f - clamp01(mActive.catching));
    // Hands go out to break a fall a shoulder's width apart, not together.
    float shoulders = 0.5f * (ch.pivot(Part::LeftUpperArm) - ch.pivot(Part::RightUpperArm)).Length();

    for (Side side : {Side::Left, Side::Right}) {
        int si = side == Side::Left ? 0 : 1;
        Limb l = armOf(side);
        float sign = side == Side::Left ? 1.0f : -1.0f;
        float urge = mHaveImpact ? impact - (si == mLeadArm ? 0.0f : lag) : 0.0f;
        float w = smoothstep(urge * gain);
        float give = 1.0f - 0.65f * mHandLoad[si];
        float alarm = mLimbAlarm[si];
        float k = (tone + kAlert + 0.45f * alarm + (0.2f + 0.7f * impact) * w * strength) * give;
        // A loaded arm yields slowly and soaks up the landing rather than springing back.
        float damping = (1.0f + mThreat) * (1.0f + 1.5f * mHandLoad[si]);
        if (w <= 0.0f)
            continue;

        Vec3 shoulder = ch.pivot(l.upper);
        Vec3 wobble = Vec3(mNoise[si * 2].sample(mTime * 1.3f), mNoise[si * 2 + 1].sample(mTime * 1.3f),
                           mNoise[3 - si].sample(mTime * 1.1f + 5.0f)) *
                      (0.07f * mThreat);
        Vec3 target = mImpactPoint + mImpactNormal * 0.05f + lateral * (sign * (shoulders + 0.5f * spread)) + wobble;
        Vec3 reach = target - shoulder;
        if (reach.Length() > 0.62f)
            target = shoulder + reach.Normalized() * 0.62f;
        Vec3 pole = -approachFlat + Vec3(0, 0.3f, 0) + lateral * (sign * 0.8f);
        TwoBoneResult ik = armTo(ch, side, target, pole, 0.97f);
        const JointDrive &du = ch.drives()[idx(l.upper)];
        const JointDrive &dl = ch.drives()[idx(l.lower)];
        set(ch, l.upper, slerp(du.target, ik.upperLocal, w), k, damping);
        set(ch, l.lower, slerp(dl.target, ik.lowerLocal, w), k * 0.9f, damping);
        set(ch, l.shoulderOrHip, Quat::sIdentity(), k * 0.5f, damping);
    }
}

void Reflexes::driveTrunkAndLegs(SimCharacter &ch, float tone)
{
    static const Pose relaxed = relaxedStandingPose();
    float curl = mThreat * (0.35f + 0.65f * mUnsupported) * mCurlGain;
    float spineK = tone + kAlert + kBrace * mThreat;
    // Nobody goes down square: the trunk turns so a hip and the lead arm's side take the fall,
    // not the back or the face.
    float twist = (mLeadArm == 0 ? 1.0f : -1.0f) * 0.2f * smoothstep((mThreat - 0.2f) / 0.4f) * mUnsupported;
    for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
        set(ch, p, Quat::sRotation(Vec3::sAxisY(), twist) * Quat::sRotation(Vec3::sAxisX(), 0.2f * curl), spineK,
            1.0f + mThreat);

    for (Side side : {Side::Left, Side::Right}) {
        Limb l = legOf(side);
        float alarm = mLimbAlarm[side == Side::Left ? 2 : 3];
        float tuck = alarm * mUnsupported;
        // Going over with the feet still down, the knees give and the body sinks into the fall
        // rather than pivoting stiff-legged about the ankles; one knee goes before the other.
        float buckle = smoothstep((alarm - 0.3f) / 0.3f) * (1.0f - mUnsupported);
        float legK = tone + kAlert + kBrace * alarm * (1.0f - 0.6f * buckle);
        float t = std::max(tuck, buckle) *
                  (1.0f + 0.25f * mNoise[side == Side::Left ? 0 : 1].sample(mTime * 0.7f + 11.0f));
        Quat hip = slerp(relaxed.local[idx(l.upper)], mLoose.local[idx(l.upper)], mLet);
        Quat knee = slerp(relaxed.local[idx(l.lower)], mLoose.local[idx(l.lower)], mLet);
        set(ch, l.upper, hip * Quat::sRotation(Vec3::sAxisX(), -0.75f * t), legK, 1.0f + mThreat);
        set(ch, l.lower, knee * Quat::sRotation(Vec3::sAxisX(), 1.2f * t), legK, 1.0f + mThreat);
    }
}

} // namespace rd
