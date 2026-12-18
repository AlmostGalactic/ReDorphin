#pragma once

#include "sim/Params.h"
#include "sim/SimCharacter.h"

#include <functional>
#include <memory>

namespace rd {

class PhysicsWorld;
class Reflexes;

using PartMask = uint32_t;
constexpr PartMask kAllParts = (1u << kNumParts) - 1;
inline PartMask bit(Part p) { return 1u << idx(p); }
PartMask maskOf(std::initializer_list<Part> parts);
PartMask armMask(Side s);
PartMask legMask(Side s);
PartMask armsMask();
PartMask legsMask();
PartMask spineMask(); // lower spine to head

// What behaviours may ask of the rest of the scene.
class BehaviourWorld {
public:
    virtual ~BehaviourWorld() = default;
    virtual bool objectState(const ObjectRef &ref, Vec3 &pos, Vec3 &vel) const = 0;
    virtual float objectMass(const ObjectRef &ref) const = 0;
    virtual SimCharacter *character(int index) = 0;
    virtual PhysicsWorld &physics() = 0;
    // Bodies making up the referenced object (every part, for a whole character).
    virtual std::vector<JPH::BodyID> objectBodies(const ObjectRef &ref) const = 0;
};

// Shapes behaviours draw in the viewport to show what they are doing (fluid cubes, targets).
struct DebugShape {
    enum class Type { Box, Line, Sphere } type = Type::Line;
    Vec3 a = Vec3::sZero();
    Vec3 b = Vec3::sZero(); // line end, or box half extents
    float radius = 0.0f;
    uint32_t colour = 0xffffffff; // 0xAABBGGRR
};

struct BehaviourContext {
    SimCharacter &ch;
    BehaviourWorld &world;
    const ParamValues &p;
    PartMask mask = kAllParts;
    int characterIndex = 0;
    float dt = 1.0f / 120.0f;
    float time = 0.0f;     // seconds since the event started
    float duration = 0.0f; // event length in seconds
    std::vector<DebugShape> *debug = nullptr;
    Reflexes *reflexes = nullptr;

    void draw(const DebugShape &s) const
    {
        if (debug)
            debug->push_back(s);
    }
};

// Writes joint drives, restricted to the joints a behaviour event targets.
class Muscles {
public:
    Muscles(SimCharacter &ch, PartMask mask) : mCh(ch), mMask(mask) {}

    bool owns(Part p) const { return (mMask & bit(p)) != 0; }
    // Joints the behaviour is actively using.
    void drive(Part p, Quat target, float stiffness, float damping = 1.0f);
    void drivePose(const Pose &pose, PartMask parts, float stiffness, float damping = 1.0f);
    // Joints the behaviour merely keeps in shape ("leg and torso stiffness"); never overrides a
    // joint another behaviour is actively using.
    void hold(Part p, Quat target, float stiffness, float damping = 1.0f);
    void holdPose(const Pose &pose, PartMask parts, float stiffness, float damping = 1.0f);
    // Lets the joint go limp (still subject to passive joint damping).
    void relax(Part p, float damping = 1.0f);
    // Joints written so far.
    PartMask written() const { return mWritten; }
    // Mixes what was written to `parts` back towards the drives that lay beneath; weight 1 keeps
    // what was written.
    void blendOver(const std::array<JointDrive, kNumParts> &below, PartMask parts, float weight);

private:
    void write(Part p, Quat target, float stiffness, float damping, int level);

    SimCharacter &mCh;
    PartMask mMask;
    PartMask mWritten = 0;
};

// Mirror image of a left-side local rotation, for the matching right-side joint.
inline Quat mirrorQuat(Quat q)
{
    return Quat(q.GetX(), -q.GetY(), -q.GetZ(), q.GetW());
}

// Behaviour "strength" variables (0..1) to joint stiffness.
inline float muscle(float strength)
{
    return 0.1f + 1.0f * clamp01(strength);
}

class Behaviour {
public:
    virtual ~Behaviour() = default;
    virtual void start(BehaviourContext &) {}
    virtual void update(BehaviourContext &ctx, Muscles &m) = 0;
    virtual void stop(BehaviourContext &) {}
};

enum class BehaviourCategory { HandsAndArms, Legs, WholeBody, PhysicalEffect };

struct BehaviourInfo {
    std::string name;
    BehaviourCategory category;
    bool conditional = false;
    std::string summary;
    std::vector<ParamDef> params;
    std::function<std::unique_ptr<Behaviour>()> create;
};

const char *categoryName(BehaviourCategory c);

} // namespace rd
