#pragma once

#include "core/MathUtil.h"

#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace JPH {
class PhysicsSystem;
class BodyInterface;
class TempAllocatorImpl;
class JobSystemThreadPool;
} // namespace JPH

namespace rd {

// Surface materials and how pairs of them interact.
enum class Material : uint8_t { Default, Ice, Rubber, Skin, Sponge, Steel, Tarmac, Velcro, Count };

struct MaterialInteraction {
    float friction;
    float restitution;
};

const char *materialName(Material m);
bool materialFromName(const std::string &name, Material &out);
MaterialInteraction interactionFor(Material a, Material b);

// What a body belongs to, packed into Jolt's per-body user data.
struct BodyTag {
    uint16_t owner = 0;    // 0 = environment, otherwise 1-based entity index
    uint8_t part = 0;
    Material material = Material::Default;

    uint64_t pack() const { return uint64_t(owner) << 16 | uint64_t(part) << 8 | uint64_t(material); }
    static BodyTag unpack(uint64_t v)
    {
        BodyTag t;
        t.owner = uint16_t(v >> 16);
        t.part = uint8_t(v >> 8);
        t.material = Material(uint8_t(v));
        return t;
    }
};

struct ContactState {
    bool touching = false;
    bool touchingEnvironment = false;
    bool touchingOther = false;   // anything but the body it belongs to
    Vec3 normal = Vec3::sZero();  // points away from the other body
    Vec3 point = Vec3::sZero();
    float supportHeight = 0.0f;   // highest environment contact point this step
};

class ContactTracker;

class PhysicsWorld {
public:
    static void initJolt();

    explicit PhysicsWorld(int maxBodies = 4096);
    ~PhysicsWorld();
    PhysicsWorld(const PhysicsWorld &) = delete;
    PhysicsWorld &operator=(const PhysicsWorld &) = delete;

    JPH::PhysicsSystem &system() { return *mSystem; }
    JPH::BodyInterface &bodies();

    void setGravity(Vec3 g);
    Vec3 gravity() const;
    void setSolverIterations(int velocity, int position);

    // Advances the world by dt and refreshes contact states.
    void step(float dt);

    JPH::BodyID addStatic(const JPH::ShapeRefC &shape, Vec3 pos, Quat rot, BodyTag tag);
    JPH::BodyID addGroundPlane(float height, Material material);

    // Contact state of a body owned by `owner`, part `part`, from the last step.
    const ContactState &contact(uint16_t owner, uint8_t part) const;
    void reserveOwner(uint16_t owner);

    // First surface along the segment, ignoring the bodies of `ignoreOwner`.
    bool castSegment(Vec3 from, Vec3 to, uint16_t ignoreOwner, Vec3 &point, Vec3 &normal) const;

private:
    std::unique_ptr<JPH::TempAllocatorImpl> mTemp;
    std::unique_ptr<JPH::JobSystemThreadPool> mJobs;
    std::unique_ptr<JPH::PhysicsSystem> mSystem;
    std::unique_ptr<ContactTracker> mContacts;
    struct Layers;
    std::unique_ptr<Layers> mLayers;
};

} // namespace rd
