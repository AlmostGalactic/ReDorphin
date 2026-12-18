#include "sim/PhysicsWorld.h"

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <thread>

namespace rd {

namespace {

namespace ObjLayer {
constexpr JPH::ObjectLayer Static = 0;
constexpr JPH::ObjectLayer Moving = 1;
constexpr JPH::ObjectLayer Count = 2;
} // namespace ObjLayer

class BPLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override
    {
        return JPH::BroadPhaseLayer(JPH::uint8(layer));
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override
    {
        return JPH::BroadPhaseLayer::Type(layer) == 0 ? "Static" : "Moving";
    }
#endif
};

class ObjVsBP final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer bp) const override
    {
        return layer == ObjLayer::Moving || JPH::BroadPhaseLayer::Type(bp) == ObjLayer::Moving;
    }
};

class ObjPairs final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override
    {
        return a == ObjLayer::Moving || b == ObjLayer::Moving;
    }
};

const char *kMaterialNames[] = {"Default", "Ice", "Rubber", "Skin", "Sponge", "Steel", "Tarmac", "Velcro"};

} // namespace

const char *materialName(Material m)
{
    return kMaterialNames[int(m)];
}

bool materialFromName(const std::string &name, Material &out)
{
    for (int i = 0; i < int(Material::Count); ++i) {
        if (name == kMaterialNames[i]) {
            out = Material(i);
            return true;
        }
    }
    return false;
}

MaterialInteraction interactionFor(Material a, Material b)
{
    constexpr MaterialInteraction Default{0.8f, 0.05f}, Icy{0.04f, 0.05f}, Bouncy{0.7f, 0.75f}, Grippy{1.3f, 0.0f},
        Soft{0.9f, 0.0f}, Sticky{2.0f, 0.0f};
    auto either = [&](Material m) { return a == m || b == m; };
    if (either(Material::Ice))
        return Icy;
    if (either(Material::Velcro))
        return Sticky;
    if (a == Material::Rubber && b == Material::Rubber)
        return Bouncy;
    if (either(Material::Rubber) || either(Material::Tarmac))
        return Grippy;
    if (either(Material::Sponge))
        return Soft;
    if (a == Material::Steel && b == Material::Steel)
        return {0.4f, 0.3f};
    return Default;
}

class ContactTracker final : public JPH::ContactListener {
public:
    void reserve(uint16_t owner)
    {
        std::lock_guard lock(mMutex);
        if (mCurrent.size() <= owner) {
            mCurrent.resize(owner + 1);
            mNext.resize(owner + 1);
        }
    }

    void beginStep()
    {
        for (auto &arr : mNext)
            arr.fill(ContactState{});
    }

    void endStep() { mCurrent.swap(mNext); }

    const ContactState &get(uint16_t owner, uint8_t part) const
    {
        static const ContactState none;
        if (owner >= mCurrent.size())
            return none;
        return mCurrent[owner][part];
    }

    void OnContactAdded(const JPH::Body &b1, const JPH::Body &b2, const JPH::ContactManifold &m,
                        JPH::ContactSettings &s) override
    {
        handle(b1, b2, m, s);
    }
    void OnContactPersisted(const JPH::Body &b1, const JPH::Body &b2, const JPH::ContactManifold &m,
                            JPH::ContactSettings &s) override
    {
        handle(b1, b2, m, s);
    }

private:
    void handle(const JPH::Body &b1, const JPH::Body &b2, const JPH::ContactManifold &m, JPH::ContactSettings &s)
    {
        BodyTag t1 = BodyTag::unpack(b1.GetUserData());
        BodyTag t2 = BodyTag::unpack(b2.GetUserData());
        MaterialInteraction mi = interactionFor(t1.material, t2.material);
        s.mCombinedFriction = mi.friction;
        s.mCombinedRestitution = mi.restitution;

        Vec3 point = Vec3(m.GetWorldSpaceContactPointOn1(0));
        std::lock_guard lock(mMutex);
        record(t1, t2, -m.mWorldSpaceNormal, point);
        record(t2, t1, m.mWorldSpaceNormal, point);
    }

    void record(BodyTag self, BodyTag other, Vec3 normal, Vec3 point)
    {
        if (self.owner == 0 || self.owner >= mNext.size())
            return;
        ContactState &c = mNext[self.owner][self.part];
        bool env = other.owner == 0;
        if (env && (!c.touchingEnvironment || point.GetY() > c.supportHeight))
            c.supportHeight = point.GetY();
        c.touching = true;
        c.touchingEnvironment = c.touchingEnvironment || env;
        c.touchingOther = c.touchingOther || other.owner != self.owner;
        c.normal = normal;
        c.point = point;
    }

    std::mutex mMutex;
    std::vector<std::array<ContactState, 256>> mCurrent, mNext;
};

struct PhysicsWorld::Layers {
    BPLayers bp;
    ObjVsBP objVsBp;
    ObjPairs pairs;
};

void PhysicsWorld::initJolt()
{
    static bool done = false;
    if (done)
        return;
    done = true;
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
}

PhysicsWorld::PhysicsWorld(int maxBodies)
{
    initJolt();
    mTemp = std::make_unique<JPH::TempAllocatorImpl>(32 * 1024 * 1024);
    int threads = std::max(1, int(std::thread::hardware_concurrency()) - 1);
    mJobs = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads);
    mLayers = std::make_unique<Layers>();
    mSystem = std::make_unique<JPH::PhysicsSystem>();
    mSystem->Init(JPH::uint(maxBodies), 0, JPH::uint(maxBodies * 4), JPH::uint(maxBodies * 4), mLayers->bp,
                  mLayers->objVsBp, mLayers->pairs);
    mContacts = std::make_unique<ContactTracker>();
    mSystem->SetContactListener(mContacts.get());
    setSolverIterations(24, 6);
}

PhysicsWorld::~PhysicsWorld() = default;

JPH::BodyInterface &PhysicsWorld::bodies()
{
    return mSystem->GetBodyInterface();
}

void PhysicsWorld::setGravity(Vec3 g)
{
    mSystem->SetGravity(g);
}

Vec3 PhysicsWorld::gravity() const
{
    return mSystem->GetGravity();
}

void PhysicsWorld::setSolverIterations(int velocity, int position)
{
    JPH::PhysicsSettings s = mSystem->GetPhysicsSettings();
    s.mNumVelocitySteps = JPH::uint(velocity);
    s.mNumPositionSteps = JPH::uint(position);
    s.mAllowSleeping = false;
    mSystem->SetPhysicsSettings(s);
}

void PhysicsWorld::step(float dt)
{
    mContacts->beginStep();
    mSystem->Update(dt, 1, mTemp.get(), mJobs.get());
    mContacts->endStep();
}

JPH::BodyID PhysicsWorld::addStatic(const JPH::ShapeRefC &shape, Vec3 pos, Quat rot, BodyTag tag)
{
    JPH::BodyCreationSettings s(shape, JPH::RVec3(pos), rot, JPH::EMotionType::Static, ObjLayer::Static);
    s.mUserData = tag.pack();
    s.mFriction = 0.8f;
    return bodies().CreateAndAddBody(s, JPH::EActivation::DontActivate);
}

JPH::BodyID PhysicsWorld::addGroundPlane(float height, Material material)
{
    JPH::ShapeRefC shape = new JPH::BoxShape(JPH::Vec3(500.0f, 1.0f, 500.0f), 0.0f);
    BodyTag tag;
    tag.material = material;
    return addStatic(shape, Vec3(0, height - 1.0f, 0), Quat::sIdentity(), tag);
}

const ContactState &PhysicsWorld::contact(uint16_t owner, uint8_t part) const
{
    return mContacts->get(owner, part);
}

void PhysicsWorld::reserveOwner(uint16_t owner)
{
    mContacts->reserve(owner);
}

bool PhysicsWorld::castSegment(Vec3 from, Vec3 to, uint16_t ignoreOwner, Vec3 &point, Vec3 &normal) const
{
    class SkipOwner final : public JPH::BodyFilter {
    public:
        explicit SkipOwner(uint16_t o) : mOwner(o) {}
        bool ShouldCollideLocked(const JPH::Body &b) const override
        {
            return BodyTag::unpack(b.GetUserData()).owner != mOwner;
        }

    private:
        uint16_t mOwner;
    };
    JPH::RRayCast ray{JPH::RVec3(from), to - from};
    JPH::RayCastResult hit;
    SkipOwner filter(ignoreOwner);
    if (!mSystem->GetNarrowPhaseQuery().CastRay(ray, hit, {}, {}, filter))
        return false;
    point = Vec3(ray.GetPointOnRay(hit.mFraction));
    JPH::BodyLockRead lock(mSystem->GetBodyLockInterface(), hit.mBodyID);
    normal = lock.Succeeded() ? lock.GetBody().GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, JPH::RVec3(point))
                              : Vec3::sAxisY();
    return true;
}

} // namespace rd
