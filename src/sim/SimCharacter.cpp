#include "sim/SimCharacter.h"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <cfloat>

namespace rd {

namespace {

using Axis = JPH::SixDOFConstraintSettings::EAxis;

// At full strength a joint reaches its torque limit about 1/6 rad (~10 degrees) from target.
constexpr float kStiffnessPerTorque = 6.0f;
// Damping as a time constant: damping = stiffness * kDampingTime.
constexpr float kDampingTime = 0.05f;
// Muscle activation: tensing takes a few hundredths of a second, letting go a little longer, and
// a new target is moved to over a similar time rather than jumped to.
constexpr float kActivationTime = 0.03f;
constexpr float kDeactivationTime = 0.06f;
constexpr float kTargetTime = 0.04f;
// Resting tissue at the default muscle tone (0.08) resists about a quarter of the weight a joint carries
// per radian, so a slack limb sags most of the way under gravity rather than holding its shape.
constexpr float kTissuePerTone = 3.0f;
constexpr Axis kRotAxes[3] = {Axis::RotationX, Axis::RotationY, Axis::RotationZ};

JPH::Ref<JPH::ShapeSettings> shapeSettings(const ShapeDef &s)
{
    switch (s.type) {
    case ShapeType::Capsule: {
        Vec3 axis = s.b - s.a;
        float half = axis.Length() * 0.5f;
        Quat rot = rotationBetween(Vec3::sAxisY(), axis.NormalizedOr(Vec3::sAxisY()));
        return new JPH::RotatedTranslatedShapeSettings((s.a + s.b) * 0.5f, rot,
                                                       new JPH::CapsuleShapeSettings(std::max(half, 0.001f), s.radius));
    }
    case ShapeType::Box: {
        float convex = std::min(0.01f, s.halfExtent.ReduceMin() * 0.5f);
        return new JPH::RotatedTranslatedShapeSettings(s.a, Quat::sIdentity(),
                                                       new JPH::BoxShapeSettings(s.halfExtent, convex));
    }
    case ShapeType::Sphere:
        return new JPH::RotatedTranslatedShapeSettings(s.a, Quat::sIdentity(), new JPH::SphereShapeSettings(s.radius));
    }
    return nullptr;
}

JPH::ShapeRefC buildShape(const PartDef &p)
{
    if (p.shapes.size() == 1)
        return shapeSettings(p.shapes[0])->Create().Get();
    JPH::StaticCompoundShapeSettings compound;
    for (const ShapeDef &s : p.shapes)
        compound.AddShape(Vec3::sZero(), Quat::sIdentity(), shapeSettings(s));
    return compound.Create().Get();
}

} // namespace

SimCharacter::SimCharacter(PhysicsWorld &world, const CharacterDef &def, uint16_t owner, const Pose &initial,
                           Material material)
    : mWorld(world), mDef(def), mOwner(owner)
{
    mStiffnessEnabled.fill(true);
    world.reserveOwner(owner);
    JPH::BodyInterface &bi = world.system().GetBodyInterface();

    mFilter = new JPH::GroupFilterTable(kNumParts);
    for (int i = 0; i < kNumParts; ++i) {
        if (def.parts[i].parent >= 0)
            mFilter->DisableCollision(JPH::CollisionGroup::SubGroupID(i),
                                      JPH::CollisionGroup::SubGroupID(def.parts[i].parent));
    }
    for (auto [a, b] : def.noCollide)
        mFilter->DisableCollision(JPH::CollisionGroup::SubGroupID(idx(a)), JPH::CollisionGroup::SubGroupID(idx(b)));

    // Bodies and constraints are created in the rest pose at the origin, where the joint frames
    // in the definition are valid; then the character is moved into its initial pose.
    for (int i = 0; i < kNumParts; ++i) {
        const PartDef &p = def.parts[i];
        JPH::BodyCreationSettings s(buildShape(p), JPH::RVec3(p.pivot), Quat::sIdentity(), JPH::EMotionType::Dynamic,
                                    1);
        s.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        s.mMassPropertiesOverride.mMass = p.mass;
        s.mLinearDamping = 0.02f;
        s.mAngularDamping = 0.1f;
        s.mMaxAngularVelocity = 60.0f;
        s.mMotionQuality = JPH::EMotionQuality::LinearCast;
        s.mAllowSleeping = false;
        s.mCollisionGroup = JPH::CollisionGroup(mFilter, owner, JPH::CollisionGroup::SubGroupID(i));
        BodyTag tag;
        tag.owner = owner;
        tag.part = uint8_t(i);
        tag.material = material;
        s.mUserData = tag.pack();
        mBodies[i] = bi.CreateAndAddBody(s, JPH::EActivation::Activate);
        mTotalMass += p.mass;
    }

    for (int i = 0; i < kNumParts; ++i) {
        const PartDef &p = def.parts[i];
        if (p.parent < 0)
            continue;
        const JointDef &j = p.joint;
        JPH::SixDOFConstraintSettings cs;
        cs.mSpace = JPH::EConstraintSpace::WorldSpace;
        cs.mPosition1 = cs.mPosition2 = JPH::RVec3(p.pivot);
        cs.mAxisX2 = j.twistAxis;
        cs.mAxisY2 = j.planeAxis;
        cs.mAxisX1 = j.parentFrameOffset * j.twistAxis;
        cs.mAxisY1 = j.parentFrameOffset * j.planeAxis;
        cs.mSwingType = JPH::ESwingType::Pyramid;
        cs.MakeFixedAxis(Axis::TranslationX);
        cs.MakeFixedAxis(Axis::TranslationY);
        cs.MakeFixedAxis(Axis::TranslationZ);
        cs.SetLimitedAxis(Axis::RotationX, j.twistMin, j.twistMax);
        cs.SetLimitedAxis(Axis::RotationY, j.swingYMin, j.swingYMax);
        cs.SetLimitedAxis(Axis::RotationZ, j.swingZMin, j.swingZMax);
        for (Axis a : kRotAxes)
            cs.mMotorSettings[a] = JPH::MotorSettings(4.0f, 1.0f, 0.0f, j.maxTorque);
        JPH::Body *b1 = world.system().GetBodyLockInterfaceNoLock().TryGetBody(mBodies[p.parent]);
        JPH::Body *b2 = world.system().GetBodyLockInterfaceNoLock().TryGetBody(mBodies[i]);
        auto *c = static_cast<JPH::SixDOFConstraint *>(cs.Create(*b1, *b2));
        c->AddRef();
        world.system().AddConstraint(c);
        mJoints[i] = c;
    }

    for (Side side : {Side::Left, Side::Right})
        for (Part p : {legOf(side).upper, legOf(side).lower, legOf(side).end})
            mLeg[idx(p)] = true;

    // What each joint swings: everything beyond it, about the joint. Only the arms, neck and head
    // are damped by it; the legs and trunk carry the balance, which is tuned to their damping.
    for (int i = 0; i < kNumParts; ++i) {
        mDistalInertia[i] = 0.0f;
        for (int j = 0; j < kNumParts; ++j) {
            int k = j;
            while (k >= 0 && k != i)
                k = def.parts[k].parent;
            if (k != i)
                continue;
            Vec3 com = Vec3(bi.GetCenterOfMassPosition(mBodies[j]));
            float r = (com - def.parts[i].pivot).Length();
            mDistalInertia[i] += def.parts[j].mass * (r * r + 0.01f);
            mCarried[i] += def.parts[j].mass * 9.81f * r;
        }
        mSwung[i] = mDistalInertia[i];
    }
    for (Part p : {Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine})
        mDistalInertia[idx(p)] = 0.0f;

    setPose(initial);
}

SimCharacter::~SimCharacter()
{
    for (JPH::SixDOFConstraint *c : mJoints) {
        if (c) {
            mWorld.system().RemoveConstraint(c);
            c->Release();
        }
    }
    JPH::BodyInterface &bi = mWorld.system().GetBodyInterface();
    for (JPH::BodyID id : mBodies) {
        bi.RemoveBody(id);
        bi.DestroyBody(id);
    }
}

Vec3 SimCharacter::pivot(Part p) const
{
    return Vec3(mWorld.system().GetBodyInterfaceNoLock().GetPosition(mBodies[idx(p)]));
}

Quat SimCharacter::rotation(Part p) const
{
    return mWorld.system().GetBodyInterfaceNoLock().GetRotation(mBodies[idx(p)]);
}

Vec3 SimCharacter::centreOfMass(Part p) const
{
    return Vec3(mWorld.system().GetBodyInterfaceNoLock().GetCenterOfMassPosition(mBodies[idx(p)]));
}

Vec3 SimCharacter::velocity(Part p) const
{
    return mWorld.system().GetBodyInterfaceNoLock().GetLinearVelocity(mBodies[idx(p)]);
}

Vec3 SimCharacter::angularVelocity(Part p) const
{
    return mWorld.system().GetBodyInterfaceNoLock().GetAngularVelocity(mBodies[idx(p)]);
}

Vec3 SimCharacter::pointOn(Part p, Vec3 restPoint) const
{
    return pivot(p) + rotation(p) * (restPoint - mDef.part(p).pivot);
}

Vec3 SimCharacter::centreOfMass() const
{
    Vec3 sum = Vec3::sZero();
    for (int i = 0; i < kNumParts; ++i)
        sum += centreOfMass(Part(i)) * mDef.parts[i].mass;
    return sum / mTotalMass;
}

Vec3 SimCharacter::centreOfMassVelocity() const
{
    Vec3 sum = Vec3::sZero();
    for (int i = 0; i < kNumParts; ++i)
        sum += velocity(Part(i)) * mDef.parts[i].mass;
    return sum / mTotalMass;
}

WorldPose SimCharacter::worldPose() const
{
    WorldPose w;
    JPH::BodyInterface &bi = mWorld.system().GetBodyInterfaceNoLock();
    for (int i = 0; i < kNumParts; ++i) {
        JPH::RVec3 pos;
        Quat rot;
        bi.GetPositionAndRotation(mBodies[i], pos, rot);
        w.pos[i] = Vec3(pos);
        w.rot[i] = rot;
    }
    return w;
}

Pose SimCharacter::currentPose() const
{
    return localPose(mDef, worldPose());
}

const ContactState &SimCharacter::contact(Part p) const
{
    return mWorld.contact(mOwner, uint8_t(idx(p)));
}

bool SimCharacter::footOnGround(Side s) const
{
    return contact(s == Side::Left ? Part::LeftFoot : Part::RightFoot).touchingEnvironment;
}

int SimCharacter::contactsWithEnvironment() const
{
    int n = 0;
    for (int i = 0; i < kNumParts; ++i)
        n += contact(Part(i)).touchingEnvironment ? 1 : 0;
    return n;
}

Vec3 SimCharacter::forward() const
{
    Vec3 f = horizontal(rotation(Part::Pelvis) * Vec3::sAxisZ());
    if (f.LengthSq() < 1e-4f)
        f = horizontal(rotation(Part::Pelvis) * Vec3::sAxisY());
    return f.NormalizedOr(Vec3::sAxisZ());
}

Quat SimCharacter::heading() const
{
    Vec3 f = forward();
    return Quat::sRotation(Vec3::sAxisY(), std::atan2(f.GetX(), f.GetZ()));
}

void SimCharacter::resetDrives()
{
    for (JointDrive &d : mDrives)
        d = JointDrive{};
}

void SimCharacter::setTissue(const Pose &rest, float tone)
{
    mRest = rest;
    for (int i = 0; i < kNumParts; ++i)
        mTissue[i] = kTissuePerTone * tone * mCarried[i];
}

void SimCharacter::applyDrives(float strengthScale, float dt)
{
    if (!mAppliedSet) {
        mApplied = mDrives;
        mAppliedSet = true;
    }
    for (int i = 1; i < kNumParts; ++i) {
        JPH::SixDOFConstraint *c = mJoints[i];
        if (!c || mSevered[i])
            continue;
        const JointDef &j = mDef.parts[i].joint;
        JointDrive d = mDrives[i];
        if (mPassive[i] || !mStiffnessEnabled[i])
            d.stiffness = 0.0f;
        JointDrive &a = mApplied[i];
        float tense = d.stiffness > a.stiffness ? kActivationTime : kDeactivationTime;
        a.stiffness += (d.stiffness - a.stiffness) * (1.0f - std::exp(-dt / tense));
        a.damping += (d.damping - a.damping) * (1.0f - std::exp(-dt / kActivationTime));
        // Leg targets come from balance feedback, which cannot wait.
        a.target = mLeg[i] ? d.target : slerp(a.target, d.target, 1.0f - std::exp(-dt / kTargetTime)).Normalized();
        d.stiffness = a.stiffness;
        d.damping = a.damping;
        d.target = a.target;
        // Stiffness above 1 is allowed for explosive actions such as jumps.
        float s = std::clamp(d.stiffness * strengthScale, 0.0f, 2.0f);
        float active = s > 0.002f ? j.maxTorque * j.springiness * kStiffnessPerTorque * std::min(s, 1.5f) : 0.0f;
        // Explicit stiffness rather than Jolt's frequency mode: a frequency spring scales with the
        // effective inertia across the joint, which the light body dominates, so an ankle would be
        // as weak as a foot is light. The muscle and the tissue pull as one spring, towards a point
        // between what each wants.
        float tissue = mPassive[i] ? 0.0f : mTissue[i];
        float stiffness = active + tissue;
        if (stiffness > 0.0f) {
            float dampingScale = std::clamp(d.damping, 0.05f, 3.0f);
            // Muscle damps in proportion to what it moves, so a weakly held limb settles instead of
            // ringing on its spring. What a behaviour asks for scales the stiffness-bound part;
            // the floor stays a fraction of critical, or a tense body would move as if through syrup.
            // Arms, neck and head are damped as a fraction of critical, as real limbs are, so they
            // overshoot and follow through instead of stopping dead like a servo; the legs keep the
            // heavier damping that balancing relies on.
            float ratio = 2.0f * mDampingRatio * std::min(dampingScale, 1.0f) * std::sqrt(active * mDistalInertia[i]);
            bool limb = !mLeg[i] && mDistalInertia[i] > 0.0f;
            float damping = (limb ? std::max(ratio, active * kDampingTime * 0.25f * dampingScale)
                                  : std::max(active * kDampingTime * dampingScale, ratio)) +
                            2.0f * 0.5f * std::sqrt(tissue * mSwung[i]);
            // Room for that damping, which a weak muscle's force limit would otherwise clip into a
            // judder; tissue is not limited the way muscle is.
            float floor = mDistalInertia[i] > 0.0f && active > 0.0f ? 0.5f : 0.0f;
            float torque = j.maxTorque * std::min(2.0f, std::max(s * 1.25f, floor)) + tissue * kPi;
            Quat target = active > 0.0f ? slerp(mRest.local[i], d.target, active / stiffness) : mRest.local[i];
            for (Axis ax : kRotAxes) {
                JPH::MotorSettings &m = c->GetMotorSettings(ax);
                m.mSpringSettings.mMode = JPH::ESpringMode::StiffnessAndDamping;
                m.mSpringSettings.mStiffness = stiffness;
                m.mSpringSettings.mDamping = damping;
                m.SetTorqueLimit(torque);
                c->SetMotorState(ax, JPH::EMotorState::Position);
            }
            c->SetTargetOrientationBS(target.Normalized());
        } else {
            float resist = mPassive[i] ? 0.0f : j.passiveDamping * std::max(d.damping, 0.0f);
            for (Axis ax : kRotAxes) {
                c->GetMotorSettings(ax).SetTorqueLimit(resist);
                c->SetMotorState(ax, resist > 0 ? JPH::EMotorState::Velocity : JPH::EMotorState::Off);
            }
            c->SetTargetAngularVelocityCS(Vec3::sZero());
        }
    }
}

void SimCharacter::addImpulse(Part p, Vec3 impulse)
{
    mWorld.system().GetBodyInterfaceNoLock().AddImpulse(mBodies[idx(p)], impulse);
}

void SimCharacter::addImpulseAt(Part p, Vec3 impulse, Vec3 worldPoint)
{
    mWorld.system().GetBodyInterfaceNoLock().AddImpulse(mBodies[idx(p)], impulse, JPH::RVec3(worldPoint));
}

void SimCharacter::addForce(Part p, Vec3 force)
{
    mWorld.system().GetBodyInterfaceNoLock().AddForce(mBodies[idx(p)], force);
}

void SimCharacter::addTorque(Part p, Vec3 torque)
{
    mWorld.system().GetBodyInterfaceNoLock().AddTorque(mBodies[idx(p)], torque);
}

void SimCharacter::setDamping(Part p, float linear, float angular)
{
    JPH::Body *b = mWorld.system().GetBodyLockInterfaceNoLock().TryGetBody(mBodies[idx(p)]);
    if (b && b->GetMotionPropertiesUnchecked()) {
        b->GetMotionProperties()->SetLinearDamping(linear);
        b->GetMotionProperties()->SetAngularDamping(angular);
    }
}

void SimCharacter::sever(Part p, bool severed)
{
    int i = idx(p);
    if (!mJoints[i])
        return;
    mSevered[i] = severed;
    mJoints[i]->SetEnabled(!severed);
}

void SimCharacter::setPassive(Part p, bool passive)
{
    int i = idx(p);
    if (!mJoints[i] || mPassive[i] == passive)
        return;
    mPassive[i] = passive;
    const JointDef &j = mDef.parts[i].joint;
    if (passive)
        mJoints[i]->SetRotationLimits(Vec3::sReplicate(-kPi), Vec3::sReplicate(kPi));
    else
        mJoints[i]->SetRotationLimits(Vec3(j.twistMin, j.swingYMin, j.swingZMin), Vec3(j.twistMax, j.swingYMax, j.swingZMax));
}

void SimCharacter::setPose(const Pose &pose, Vec3 linearVelocity)
{
    WorldPose w = forwardKinematics(mDef, pose);
    JPH::BodyInterface &bi = mWorld.system().GetBodyInterface();
    for (int i = 0; i < kNumParts; ++i) {
        bi.SetPositionAndRotation(mBodies[i], JPH::RVec3(w.pos[i]), w.rot[i], JPH::EActivation::Activate);
        bi.SetLinearAndAngularVelocity(mBodies[i], linearVelocity, Vec3::sZero());
    }
}

void SimCharacter::setKinematic(bool kinematic)
{
    JPH::BodyInterface &bi = mWorld.system().GetBodyInterface();
    for (JPH::BodyID id : mBodies)
        bi.SetMotionType(id, kinematic ? JPH::EMotionType::Kinematic : JPH::EMotionType::Dynamic,
                         JPH::EActivation::Activate);
}

void SimCharacter::moveKinematic(const Pose &pose, float dt)
{
    WorldPose w = forwardKinematics(mDef, pose);
    JPH::BodyInterface &bi = mWorld.system().GetBodyInterface();
    for (int i = 0; i < kNumParts; ++i)
        bi.MoveKinematic(mBodies[i], JPH::RVec3(w.pos[i]), w.rot[i], dt);
}

} // namespace rd
