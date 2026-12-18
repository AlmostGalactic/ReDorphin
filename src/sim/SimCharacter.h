#pragma once

#include "character/Pose.h"
#include "sim/PhysicsWorld.h"

#include <Jolt/Core/Reference.h>
#include <Jolt/Physics/Body/BodyID.h>

#include <array>

namespace JPH {
class SixDOFConstraint;
class GroupFilterTable;
} // namespace JPH

namespace rd {

// Muscle command for one joint for one simulation step.
struct JointDrive {
    Quat target = Quat::sIdentity(); // local rotation relative to rest, parent body space
    float stiffness = 0.0f;          // 0 = limp, 1 = full strength
    float damping = 1.0f;            // scales the damping ratio
    // Who set this drive: 0 = resting muscle tone, 1 = a behaviour holding a joint as a side
    // effect, 2 = a behaviour actively using the joint. Higher levels win; at equal level the
    // event on the higher timeline track wins.
    int level = 0;
};

class SimCharacter {
public:
    SimCharacter(PhysicsWorld &world, const CharacterDef &def, uint16_t owner, const Pose &initial,
                 Material material = Material::Skin);
    ~SimCharacter();
    SimCharacter(const SimCharacter &) = delete;
    SimCharacter &operator=(const SimCharacter &) = delete;

    const CharacterDef &def() const { return mDef; }
    uint16_t owner() const { return mOwner; }

    Vec3 pivot(Part p) const;   // joint position
    Quat rotation(Part p) const;
    Vec3 centreOfMass(Part p) const;
    Vec3 velocity(Part p) const;        // linear velocity of the part's centre of mass
    Vec3 angularVelocity(Part p) const;
    float mass(Part p) const { return mDef.part(p).mass; }
    Vec3 pointOn(Part p, Vec3 restPoint) const;

    Vec3 centreOfMass() const;
    Vec3 centreOfMassVelocity() const;
    float totalMass() const { return mTotalMass; }

    WorldPose worldPose() const;
    Pose currentPose() const;

    const ContactState &contact(Part p) const;
    bool footOnGround(Side s) const;
    int contactsWithEnvironment() const;

    // Character heading: forward direction of the pelvis projected on the ground.
    Vec3 forward() const;
    Quat heading() const;

    std::array<JointDrive, kNumParts> &drives() { return mDrives; }
    void resetDrives();
    // Muscles take a moment to tense and to let go, so what is applied trails what was asked for.
    void applyDrives(float strengthScale, float dt);
    void setDampingRatio(float r) { mDampingRatio = r; }
    // The body's own tissue: each joint is pulled gently towards `rest`, as stiff as `tone` of the
    // weight it carries, whatever its muscles are doing.
    void setTissue(const Pose &rest, float tone);
    const Pose &restPose() const { return mRest; }

    void addImpulse(Part p, Vec3 impulse);
    void addImpulseAt(Part p, Vec3 impulse, Vec3 worldPoint);
    void addForce(Part p, Vec3 force);
    void addTorque(Part p, Vec3 torque);
    void setDamping(Part p, float linear, float angular);

    void sever(Part p, bool severed);
    bool isSevered(Part p) const { return mSevered[idx(p)]; }
    // A passive joint ignores its limits and muscles; used by "sever, switch off children".
    void setPassive(Part p, bool passive);
    void setStiffnessEnabled(Part p, bool enabled) { mStiffnessEnabled[idx(p)] = enabled; }

    JPH::BodyID body(Part p) const { return mBodies[idx(p)]; }

    // Teleports the whole character into `pose` with the given velocity; used for initial
    // conditions and keyframed modes.
    void setPose(const Pose &pose, Vec3 linearVelocity = Vec3::sZero());
    void setKinematic(bool kinematic);
    void moveKinematic(const Pose &pose, float dt);

private:
    PhysicsWorld &mWorld;
    const CharacterDef &mDef;
    uint16_t mOwner;
    float mTotalMass = 0;
    std::array<JPH::BodyID, kNumParts> mBodies;
    std::array<JPH::SixDOFConstraint *, kNumParts> mJoints{};
    std::array<JointDrive, kNumParts> mDrives;
    std::array<bool, kNumParts> mSevered{};
    std::array<bool, kNumParts> mPassive{};
    std::array<bool, kNumParts> mStiffnessEnabled;
    std::array<float, kNumParts> mDistalInertia{};
    std::array<float, kNumParts> mSwung{};   // inertia of everything beyond each joint
    std::array<float, kNumParts> mCarried{}; // N m of weight hanging from each joint, held out level
    std::array<float, kNumParts> mTissue{};  // N m per radian
    Pose mRest;
    std::array<JointDrive, kNumParts> mApplied;
    bool mAppliedSet = false;
    float mDampingRatio = 0.4f;
    std::array<bool, kNumParts> mLeg{};
    JPH::Ref<JPH::GroupFilterTable> mFilter;
};

} // namespace rd
