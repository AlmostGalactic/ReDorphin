#include "behaviours/Motor.h"
#include "behaviours/Registry.h"

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <cmath>

namespace rd {

namespace {

std::vector<JPH::BodyID> targetBodies(BehaviourContext &ctx, const ObjectList &list)
{
    std::vector<JPH::BodyID> out;
    if (list.empty())
        return ctx.world.objectBodies(ObjectRef{ObjectRef::Kind::Character, ctx.characterIndex, -1});
    for (const ObjectRef &r : list)
        for (JPH::BodyID id : ctx.world.objectBodies(r))
            out.push_back(id);
    return out;
}

class Damping : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        mBodies = targetBodies(ctx, ctx.p.list("MassObjects"));
        float lin = ctx.p.get("Linear Velocity Damping") * 0.3f;
        float ang = ctx.p.get("Angular Velocity Damping") * 0.3f;
        JPH::BodyLockInterfaceNoLock const &locks = ctx.world.physics().system().GetBodyLockInterfaceNoLock();
        for (JPH::BodyID id : mBodies) {
            JPH::BodyLockWrite lock(locks, id);
            if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
                lock.GetBody().GetMotionProperties()->SetLinearDamping(lin);
                lock.GetBody().GetMotionProperties()->SetAngularDamping(ang);
            }
        }
    }

    void stop(BehaviourContext &ctx) override
    {
        JPH::BodyLockInterfaceNoLock const &locks = ctx.world.physics().system().GetBodyLockInterfaceNoLock();
        for (JPH::BodyID id : mBodies) {
            JPH::BodyLockWrite lock(locks, id);
            if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
                lock.GetBody().GetMotionProperties()->SetLinearDamping(0.02f);
                lock.GetBody().GetMotionProperties()->SetAngularDamping(0.1f);
            }
        }
    }

private:
    std::vector<JPH::BodyID> mBodies;
};

// Push and Twist: a force or torque held over the length of the event.
template <bool Torque>
class Load : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        const ParamValues &p = ctx.p;
        const char *x = Torque ? "Torque X" : "Force X";
        const char *y = Torque ? "Torque Y" : "Force Y";
        const char *z = Torque ? "Torque Z" : "Force Z";
        Vec3 v(p.get(x), p.get(y), p.get(z));
        if (p.flag("Oscillation"))
            v *= std::sin(2.0f * kPi * p.get("Frequency") * ctx.time);
        bool local = p.integer("Reference Frame") == 1;
        JPH::BodyInterface &bi = ctx.world.physics().system().GetBodyInterfaceNoLock();
        std::vector<JPH::BodyID> bodies = targetBodies(ctx, p.list("TargetMassObjects"));
        for (JPH::BodyID id : bodies) {
            Vec3 f = local ? bi.GetRotation(id) * v : v;
            if (Torque)
                bi.AddTorque(id, f);
            else
                bi.AddForce(id, f);
        }
        if (!bodies.empty()) {
            Vec3 at = Vec3(bi.GetCenterOfMassPosition(bodies.back()));
            Vec3 dir = (local ? bi.GetRotation(bodies.back()) * v : v);
            float scale = p.get("Arrow Scale", 1.0f) * 0.002f;
            ctx.draw({DebugShape::Type::Line, at, at + dir * scale, 0, Torque ? 0xff40c0ffu : 0xff4040ffu});
        }
    }
};

class Hold : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        const ParamValues &p = ctx.p;
        const ObjectList &from = p.list("ConstraintFromObject");
        const ObjectList &to = p.list("ConstraintToObject");
        if (from.empty() || to.empty())
            return;
        std::vector<JPH::BodyID> a = ctx.world.objectBodies(from.back());
        std::vector<JPH::BodyID> b = ctx.world.objectBodies(to.back());
        if (a.empty() || b.empty())
            return;
        mTimer += ctx.dt;
        JPH::PhysicsSystem &sys = ctx.world.physics().system();
        JPH::BodyInterface &bi = sys.GetBodyInterfaceNoLock();
        Vec3 pa = Vec3(bi.GetCenterOfMassPosition(a[0]));
        Vec3 pb = Vec3(bi.GetCenterOfMassPosition(b[0]));
        ctx.draw({DebugShape::Type::Line, pa, pb, 0, mConstraint ? 0xff40ff40u : 0x80ffffffu});

        switch (mState) {
        case State::Idle: {
            bool near = (pa - pb).Length() - 0.1f < p.get("Proximity", 0.2f);
            if (p.flag("Use Proximity Trigger") && !near)
                return;
            create(sys, a[0], b[0], p.integer("Constraint type"));
            mState = State::Holding;
            mTimer = 0;
            return;
        }
        case State::Holding:
            if (mTimer < p.get("Hold Duration"))
                return;
            release(sys);
            mState = State::Disabled;
            mTimer = 0;
            return;
        case State::Disabled:
            if (mTimer >= p.get("Disable Duration")) {
                mState = State::Idle;
                mTimer = 0;
            }
            return;
        }
    }

    void stop(BehaviourContext &ctx) override { release(ctx.world.physics().system()); }

private:
    void create(JPH::PhysicsSystem &sys, JPH::BodyID a, JPH::BodyID b, int type)
    {
        const JPH::BodyID ids[2] = {a, b};
        JPH::BodyLockMultiWrite lock(sys.GetBodyLockInterfaceNoLock(), ids, 2);
        JPH::Body *ba = lock.GetBody(0);
        JPH::Body *bb = lock.GetBody(1);
        if (!ba || !bb)
            return;
        if (type == 1) {
            JPH::PointConstraintSettings s;
            s.mPoint1 = s.mPoint2 = ba->GetCenterOfMassPosition();
            mConstraint = s.Create(*ba, *bb);
        } else if (type == 2) {
            JPH::SixDOFConstraintSettings s;
            s.mPosition1 = s.mPosition2 = ba->GetCenterOfMassPosition();
            s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationX);
            s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationY);
            s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationZ);
            mConstraint = s.Create(*ba, *bb);
        } else {
            JPH::FixedConstraintSettings s;
            s.mAutoDetectPoint = true;
            mConstraint = s.Create(*ba, *bb);
        }
        sys.AddConstraint(mConstraint);
    }

    void release(JPH::PhysicsSystem &sys)
    {
        if (mConstraint) {
            sys.RemoveConstraint(mConstraint);
            mConstraint = nullptr;
        }
    }

    enum class State { Idle, Holding, Disabled } mState = State::Idle;
    float mTimer = 0;
    JPH::Ref<JPH::Constraint> mConstraint;
};

// Forces a body of fluid would exert: buoyancy, drag and an optional current, inside a cube
// that can bob up and down like a swell.
class Fluid : public Behaviour {
public:
    void update(BehaviourContext &ctx, Muscles &) override
    {
        const ParamValues &p = ctx.p;
        float size = p.get("Cube Size", 4.0f);
        Vec3 centre(p.get("Cube Position X"), p.get("Cube Position Y"), p.get("Cube Position Z"));
        Vec3 wave(p.get("Waving X"), p.get("Waving Y"), p.get("Waving Z"));
        Vec3 waveVel = Vec3::sZero();
        if (p.flag("Waving") && wave.LengthSq() > 0) {
            float w = 2.0f * kPi * p.get("Wave Frequency");
            float ph = w * ctx.time + 2.0f * kPi * p.get("Wave Initial Offset");
            float amp = p.get("Wave Amplitude");
            centre += wave.Normalized() * (amp * std::sin(ph));
            waveVel = wave.Normalized() * (amp * w * std::cos(ph));
        }
        Vec3 stream = p.flag("Stream") ? Vec3(p.get("Stream Velocity X"), p.get("Stream Velocity Y"),
                                              p.get("Stream Velocity Z"))
                                       : Vec3::sZero();
        if (p.flag("Cube Motion On Stream"))
            stream += waveVel;
        float half = size * 0.5f;
        float surface = centre.GetY() + half;
        float density = p.get("Fluid Density", 1000.0f);
        float drag = p.get("Drag", 200.0f);
        float turbulent = p.get("Turbulent Drag", 200.0f);
        float angular = p.get("Angular Drag", 50.0f);
        Vec3 g = ctx.world.physics().gravity();

        uint32_t alpha = uint32_t(255.0f * (1.0f - clamp01(p.get("Transparency", 0.3f)))) << 24;
        ctx.draw({DebugShape::Type::Box, centre, Vec3::sReplicate(half), 0, alpha | 0x00b07030u});

        JPH::BodyLockInterfaceNoLock const &locks = ctx.world.physics().system().GetBodyLockInterfaceNoLock();
        for (JPH::BodyID id : targetBodies(ctx, p.list("Fluid Objects"))) {
            JPH::BodyLockWrite lock(locks, id);
            if (!lock.Succeeded() || !lock.GetBody().IsDynamic())
                continue;
            JPH::Body &body = lock.GetBody();
            Vec3 c = Vec3(body.GetCenterOfMassPosition());
            Vec3 rel = c - centre;
            if (std::fabs(rel.GetX()) > half || std::fabs(rel.GetZ()) > half || rel.GetY() < -half)
                continue;
            float volume = body.GetShape()->GetVolume();
            float r = 0.5f * std::cbrt(volume);
            float frac = clamp01((surface - (c.GetY() - r)) / std::max(2.0f * r, 1e-3f));
            if (frac <= 0)
                continue;
            float v = volume * frac;
            Vec3 vr = body.GetLinearVelocity() - stream;
            Vec3 f = -g * (density * v) - vr * (drag * v * 10.0f) - vr * (vr.Length() * turbulent * v * 10.0f);
            body.AddForce(f);
            body.AddTorque(-body.GetAngularVelocity() * (angular * v * 10.0f));
        }
    }
};

} // namespace

void reg::effects(std::vector<BehaviourInfo> &out)
{
    using C = BehaviourCategory;
    out.push_back({"Damping",
                   C::PhysicalEffect,
                   false,
                   "Damps how fast the chosen bodies move and spin.",
                   {pFloat("Linear Velocity Damping", 0, 100, 10.0f), pFloat("Angular Velocity Damping", 0, 100, 10.0f),
                    pObjects("MassObjects", "Empty means the whole character.")},
                   make<Damping>()});
    std::vector<ParamDef> hold = {pFloat("Hold Duration", 0, 1000, 2.0f), pFloat("Disable Duration", 0, 1000, 2.0f),
                                  pBool("Use Proximity Trigger", true), pFloat("Proximity", 0.001f, 1000, 0.2f),
                                  pObjects("ConstraintFromObject"), pObjects("ConstraintToObject"),
                                  pChoice("Constraint type", {"Attach bodies", "Pin position", "Pin rotation"}, 0)};
    out.push_back({"Hold", C::PhysicalEffect, false,
                   "Sticks two objects together when they touch, for a while, then lets go.", hold, make<Hold>()});
    std::vector<ParamDef> fluid = {pFloat("Fluid Density", 0, 100000, 1000.0f),
                                   pFloat("Drag", 0, 100000, 200.0f),
                                   pFloat("Turbulent Drag", 0, 100000, 200.0f),
                                   pFloat("Angular Drag", 0, 100000, 50.0f),
                                   pBool("Stream", false),
                                   pFloat("Stream Velocity X", -1000, 1000, 0.0f),
                                   pFloat("Stream Velocity Y", -1000, 1000, 0.0f),
                                   pFloat("Stream Velocity Z", -1000, 1000, 0.0f),
                                   pBool("Cube Motion On Stream", false),
                                   pBool("Waving", false),
                                   pFloat("Waving X", -1000, 1000, 0.0f),
                                   pFloat("Waving Y", -1000, 1000, 0.0f),
                                   pFloat("Waving Z", -1000, 1000, 0.0f),
                                   pFloat("Wave Frequency", 0, 100, 0.5f),
                                   pFloat("Wave Amplitude", 0, 100, 0.2f),
                                   pFloat("Wave Initial Offset", 0, 1, 0.5f),
                                   pFloat("Cube Size", 0.01f, 1000, 4.0f),
                                   pFloat("Cube Position X", -1000, 1000, 0.0f),
                                   pFloat("Cube Position Y", -1000, 1000, 0.0f),
                                   pFloat("Cube Position Z", -1000, 1000, 0.0f),
                                   pFloat("Transparency", 0, 1, 0.3f),
                                   pObjects("Fluid Objects", "Empty means the whole character.")};
    out.push_back({"Fluid", C::PhysicalEffect, false, "Buoyancy, drag and currents from a cube of fluid.", fluid,
                   make<Fluid>()});
    std::vector<ParamDef> push = {pFloat("Force X", -100000, 100000, 0.0f), pFloat("Force Y", -100000, 100000, 0.0f),
                                  pFloat("Force Z", -100000, 100000, 0.0f), pChoice("Reference Frame", {"World", "Local"}, 0),
                                  pBool("Oscillation", false), pFloat("Frequency", 0, 100, 0.5f),
                                  pFloat("Arrow Scale", 0, 100, 1.0f), pObjects("TargetMassObjects")};
    out.push_back({"Push", C::PhysicalEffect, false, "A force held on the target mass objects over many frames.", push,
                   make<Load<false>>()});
    std::vector<ParamDef> twist = {pFloat("Torque X", -100000, 100000, 0.0f), pFloat("Torque Y", -100000, 100000, 0.0f),
                                   pFloat("Torque Z", -100000, 100000, 0.0f),
                                   pChoice("Reference Frame", {"World", "Local"}, 0), pBool("Oscillation", false),
                                   pFloat("Frequency", 0, 100, 0.5f), pFloat("Arrow Scale", 0, 100, 1.0f),
                                   pObjects("TargetMassObjects")};
    out.push_back({"Twist", C::PhysicalEffect, false, "A torque held on the target mass objects over many frames.",
                   twist, make<Load<true>>()});
}

} // namespace rd
