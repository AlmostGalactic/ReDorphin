#include "sim/Simulator.h"

#include "behaviours/BehaviourLibrary.h"
#include "character/Rig.h"
#include "character/StandardCharacter.h"

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace rd {

namespace {

JPH::ShapeRefC propShape(const PropInstance &p)
{
    switch (p.shape) {
    case ShapeType::Box:
        return new JPH::BoxShape(p.size, std::min(0.02f, p.size.ReduceMin() * 0.5f));
    case ShapeType::Sphere:
        return new JPH::SphereShape(p.size.GetX());
    case ShapeType::Capsule:
        return new JPH::CapsuleShape(p.size.GetY(), p.size.GetX());
    }
    return nullptr;
}

PartMask maskFromTargets(const EventDef &e)
{
    PartMask m = 0;
    for (const ObjectRef &r : e.targets) {
        if (r.kind != ObjectRef::Kind::Character || r.index != e.character)
            continue;
        if (r.part < 0)
            return kAllParts;
        m |= 1u << r.part;
    }
    return m ? m : kAllParts;
}

// Seconds over which an event's muscles take over from, and hand back to, what lies beneath.
constexpr float kFadeIn = 0.15f;
constexpr float kFadeOut = 0.4f;

// Which way a body faces, along the ground: the way the pelvis faces when upright, the way the
// spine runs when lying down.
Vec3 facing(const WorldPose &w)
{
    Vec3 f = horizontal(w.rot[0] * Vec3::sAxisZ()) + horizontal(w.pos[idx(Part::Neck)] - w.pos[0]) * 2.0f;
    return f.NormalizedOr(Vec3::sAxisZ());
}

// The time of the clip's frame most like `pose`, whichever way it faces: joint angles, how the
// pelvis is tilted and how high it is.
float closestFrame(const CharacterDef &def, const Clip &clip, const Pose &pose, float from)
{
    WorldPose now = forwardKinematics(def, pose);
    float low = 1e9f;
    for (const Vec3 &p : now.pos)
        low = std::min(low, p.GetY());
    float best = 1e30f, bestT = from;
    int first = std::clamp(int(from / clip.frameTime), 0, int(clip.frames.size()) - 1);
    for (int f = first; f < int(clip.frames.size()); ++f) {
        const Pose &c = clip.frames[f];
        WorldPose w = forwardKinematics(def, c);
        float cost = 0.0f;
        for (int i = 1; i < kNumParts; ++i)
            cost += toRotationVector(c.local[i] * pose.local[i].Conjugated()).Length() * def.parts[i].mass;
        cost /= def.totalMass();
        cost += 2.0f * std::acos(std::clamp((w.rot[0] * Vec3::sAxisY()).Dot(now.rot[0] * Vec3::sAxisY()), -1.0f, 1.0f));
        float clipLow = 1e9f;
        for (const Vec3 &p : w.pos)
            clipLow = std::min(clipLow, p.GetY());
        cost += 3.0f * std::fabs((w.pos[0].GetY() - clipLow) - (now.pos[0].GetY() - low));
        if (cost < best) {
            best = cost;
            bestT = f * clip.frameTime;
        }
    }
    return bestT;
}

bool writesMuscles(const EventDef &e)
{
    if (e.kind == EventKind::ActivePose)
        return true;
    if (e.kind == EventKind::Animation)
        return e.params.integer("Physics") == 1;
    if (e.kind != EventKind::Behaviour)
        return false;
    const BehaviourInfo *info = findBehaviour(e.behaviour);
    return info && info->category != BehaviourCategory::PhysicalEffect;
}

void forEachDescendant(const CharacterDef &def, Part root, const std::function<void(Part)> &fn)
{
    for (int i = 0; i < kNumParts; ++i) {
        int p = def.parts[i].parent;
        while (p >= 0) {
            if (p == idx(root)) {
                fn(Part(i));
                break;
            }
            p = def.parts[p].parent;
        }
    }
}

} // namespace

Simulator::Simulator() = default;
Simulator::~Simulator()
{
    mRunning.clear();
    mChars.clear();
}

void Simulator::reset(const Scene &scene)
{
    mRunning.clear();
    mChars.clear();
    mDefs.clear();
    mProps.clear();
    mWorld.reset();
    mFrames.clear();
    mFrame = 0;
    mGrab = Grab{};
    mScene = scene;

    mWorld = std::make_unique<PhysicsWorld>();
    mWorld->setGravity(scene.settings.gravity);
    mWorld->setSolverIterations(scene.settings.solverIterations, 6);
    if (scene.settings.groundPlane)
        mWorld->addGroundPlane(0.0f, scene.settings.groundMaterial);

    for (size_t i = 0; i < scene.characters.size(); ++i) {
        const CharacterInstance &c = scene.characters[i];
        mDefs.push_back(characterDefFor(c.rig));
        auto ch = std::make_unique<SimCharacter>(*mWorld, *mDefs.back(), uint16_t(i + 1), scene.initialPose(int(i)),
                                                 c.material);
        ch->setDampingRatio(c.muscleDamping);
        if (c.velocity.LengthSq() > 0)
            ch->setPose(scene.initialPose(int(i)), c.velocity);
        mChars.push_back(std::move(ch));
    }
    mModes.assign(mChars.size(), SimMode::Full);
    mReflexes.assign(mChars.size(), Reflexes{});
    for (size_t i = 0; i < mReflexes.size(); ++i) {
        uint32_t seed = uint32_t(i) * 2654435761u;
        for (char ch : scene.characters[i].name)
            seed = seed * 31u + uint8_t(ch);
        mReflexes[i].reset(seed);
        mChars[i]->setTissue(restingPose(seed), scene.characters[i].muscleTone);
        mReflexes[i].startleGain = scene.characters[i].startle;
    }

    JPH::BodyInterface &bi = mWorld->bodies();
    for (size_t i = 0; i < scene.props.size(); ++i) {
        const PropInstance &p = scene.props[i];
        BodyTag tag;
        tag.part = uint8_t(i);
        tag.material = p.material;
        JPH::BodyCreationSettings s(propShape(p), JPH::RVec3(p.position), p.rotation,
                                    p.dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static,
                                    p.dynamic ? 1 : 0);
        s.mUserData = tag.pack();
        if (p.dynamic) {
            s.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            s.mMassPropertiesOverride.mMass = std::max(p.mass, 0.01f);
            s.mLinearVelocity = p.velocity;
            s.mMotionQuality = JPH::EMotionQuality::LinearCast;
            s.mAllowSleeping = false;
        }
        mProps.push_back(bi.CreateAndAddBody(s, JPH::EActivation::Activate));
    }

    mWorld->system().OptimizeBroadPhase();
    mFrames.push_back(capture());
}

float Simulator::simulatedSeconds() const
{
    return float(mFrame) / float(mScene.settings.frameRate);
}

void Simulator::stepFrame()
{
    auto t0 = std::chrono::steady_clock::now();
    const int f = mFrame;
    for (int i = 0; i < int(mScene.events.size()); ++i) {
        const EventDef &e = mScene.events[i];
        bool valid = e.character >= 0 && e.character < int(mChars.size());
        bool active = valid && e.activeAt(f);
        auto it = mRunning.find(i);
        bool running = it != mRunning.end();
        if (running && active && it->second.endedAt >= 0) {
            stopEvent(i);
            running = false;
        }
        if (active && !running) {
            startEvent(i);
        } else if (!active && running) {
            // Muscles let go over a moment rather than snapping to whatever is underneath.
            Running &run = it->second;
            bool fades = valid && writesMuscles(e) && e.enabled;
            if (run.endedAt < 0 && fades)
                run.endedAt = f;
            if (!fades || float(f - run.endedAt) / float(mScene.settings.frameRate) >= kFadeOut)
                stopEvent(i);
        }
    }

    const int substeps = std::max(1, mScene.settings.simulationRate / mScene.settings.frameRate);
    const float dt = 1.0f / float(mScene.settings.frameRate * substeps);
    std::vector<DebugShape> debug;
    for (int s = 0; s < substeps; ++s) {
        for (const EventDef &e : mScene.events)
            if (e.kind == EventKind::Force && e.enabled && e.start == f)
                applyForceEvent(e, s, substeps);
        debug.clear();
        driveCharacters(dt, float(s) * dt, debug);
        applyGrab(dt);
        mWorld->step(dt);
    }
    ++mFrame;
    FrameState fs = capture();
    fs.debug = std::move(debug);
    mFrames.push_back(std::move(fs));
    mLastStepMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void Simulator::driveCharacters(float dt, float frameTime, std::vector<DebugShape> &debug)
{
    const float fps = float(mScene.settings.frameRate);

    std::vector<int> order;
    for (auto &[i, run] : mRunning)
        order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const EventDef &ea = mScene.events[a], &eb = mScene.events[b];
        return ea.track != eb.track ? ea.track < eb.track : ea.start < eb.start;
    });

    for (size_t c = 0; c < mChars.size(); ++c) {
        SimCharacter &ch = *mChars[c];
        bool full = mModes[c] == SimMode::Full;
        if (!full) {
            // The latest animation playing on the character moves it; physics only pushes others.
            const EventDef *anim = nullptr;
            const Running *animRun = nullptr;
            for (int i : order) {
                const EventDef &e = mScene.events[i];
                const Running &run = mRunning[i];
                if (e.kind == EventKind::Animation && e.params.integer("Physics") == 0 && e.character == int(c) &&
                    run.clip && run.endedAt < 0 &&
                    (!anim || e.start >= anim->start)) {
                    anim = &e;
                    animRun = &run;
                }
            }
            if (anim)
                ch.moveKinematic(animationPose(*anim, *animRun, float(mFrame - anim->start) / fps + frameTime + dt), dt);
        }
        if (full) {
            ch.resetDrives();
            bool engaged = false;
            for (int i : order)
                engaged |= mScene.events[i].character == int(c) && writesMuscles(mScene.events[i]);
            mReflexes[c].update(ch, *mWorld, mScene.characters[c].muscleTone, engaged, dt);
        }
        for (int i : order) {
            const EventDef &e = mScene.events[i];
            if (e.character != int(c))
                continue;
            Running &run = mRunning[i];
            float t = float(mFrame - e.start) / fps + frameTime;
            // Each event's muscles come in and let go gradually over what lies beneath them; one
            // that starts with the scene has nothing to come in over.
            float weight = e.start <= 0 ? 1.0f : std::min(1.0f, t / kFadeIn);
            if (run.endedAt >= 0)
                weight *= 1.0f - clamp01((float(mFrame - run.endedAt) / fps + frameTime) / kFadeOut);
            std::array<JointDrive, kNumParts> below = ch.drives();
            Muscles m(ch, maskFromTargets(e));
            if (e.kind == EventKind::Behaviour && run.behaviour) {
                BehaviourContext ctx{ch, *this, e.params, maskFromTargets(e), int(c), dt, t,
                                     float(e.end - e.start) / fps, &debug, &mReflexes[c]};
                if (!run.started) {
                    run.behaviour->start(ctx);
                    run.started = true;
                }
                if (full || findBehaviour(e.behaviour)->category == BehaviourCategory::PhysicalEffect)
                    run.behaviour->update(ctx, m);
            } else if (e.kind == EventKind::ActivePose && full) {
                const Pose &pose = e.pose ? *e.pose : run.capturedPose;
                float strength = e.params.get("Strength", 1.0f);
                float blend = e.params.get("Blend period");
                float ramp = blend > 0 ? clamp01(t / blend) : 1.0f;
                float k = (1.0f - std::exp(-strength / 8.0f)) * 1.4f * ramp;
                m.drivePose(pose, kAllParts, k);
            } else if (e.kind == EventKind::Animation && full && run.clip && e.params.integer("Physics") == 1) {
                followClip(ch, mReflexes[c], e, run, m, t, dt, weight);
            }
            m.blendOver(below, kAllParts, weight);
        }
        if (full)
            ch.applyDrives(mScene.settings.strengthScale, dt);
    }
}

void Simulator::startEvent(int index)
{
    const EventDef &e = mScene.events[index];
    Running run;
    SimCharacter &ch = *mChars[e.character];
    switch (e.kind) {
    case EventKind::Behaviour:
        if (const BehaviourInfo *info = findBehaviour(e.behaviour))
            run.behaviour = info->create();
        break;
    case EventKind::ActivePose:
        run.capturedPose = ch.currentPose();
        break;
    case EventKind::Constraint: {
        JPH::PhysicsSystem &sys = mWorld->system();
        std::vector<JPH::BodyID> bodies;
        for (const ObjectRef &r : e.targets)
            for (JPH::BodyID id : objectBodies(r))
                bodies.push_back(id);
        if (bodies.empty())
            break;
        int type = e.params.integer("Type");
        JPH::BodyLockInterfaceNoLock const &locks = sys.GetBodyLockInterfaceNoLock();
        auto link = [&](JPH::BodyID a, JPH::BodyID b) {
            JPH::Body *ba = locks.TryGetBody(a);
            JPH::Body *bb = b.IsInvalid() ? &JPH::Body::sFixedToWorld : locks.TryGetBody(b);
            if (!ba || !bb || ba == bb)
                return;
            JPH::Ref<JPH::Constraint> c;
            if (type == 1) {
                JPH::PointConstraintSettings s;
                s.mPoint1 = s.mPoint2 = ba->GetCenterOfMassPosition();
                c = s.Create(*ba, *bb);
            } else if (type == 2) {
                JPH::SixDOFConstraintSettings s;
                s.mPosition1 = s.mPosition2 = ba->GetCenterOfMassPosition();
                s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationX);
                s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationY);
                s.MakeFixedAxis(JPH::SixDOFConstraintSettings::RotationZ);
                c = s.Create(*ba, *bb);
            } else {
                JPH::FixedConstraintSettings s;
                s.mAutoDetectPoint = true;
                c = s.Create(*ba, *bb);
            }
            sys.AddConstraint(c);
            run.constraints.push_back(c);
        };
        if (type == 3) { // lock with parent: the last object leads the rest
            for (size_t i = 0; i + 1 < bodies.size(); ++i)
                link(bodies[i], bodies.back());
        } else if (type == 4) { // join bodies
            for (size_t i = 1; i < bodies.size(); ++i)
                link(bodies[i], bodies[0]);
        } else {
            for (JPH::BodyID id : bodies)
                link(id, JPH::BodyID());
        }
        break;
    }
    case EventKind::Sever:
        applySever(e);
        break;
    case EventKind::Simulation:
        applySimMode(e.character, SimMode(e.params.integer("Simulation mode")));
        break;
    case EventKind::Animation: {
        run.clip = clip(e.clip);
        if (!run.clip)
            break;
        run.blendFrom = ch.currentPose();
        run.clipFrom = e.params.get("Clip start");
        if (e.params.flag("Match pose"))
            run.clipFrom = closestFrame(ch.def(), *run.clip, run.blendFrom, run.clipFrom);
        if (e.params.flag("Align to character")) {
            // The clip's first frame is turned to face the way the character does and moved under
            // it, its lowest joint on whatever the character's lowest joint is on.
            WorldPose first = forwardKinematics(ch.def(), run.clip->sample(run.clipFrom, e.params.flag("Loop")));
            WorldPose now = forwardKinematics(ch.def(), run.blendFrom);
            Vec3 theirs = facing(first), ours = facing(now);
            float turn = std::atan2(ours.GetX(), ours.GetZ()) - std::atan2(theirs.GetX(), theirs.GetZ());
            run.clipTurn = Quat::sRotation(Vec3::sAxisY(), turn);
            Vec3 at = run.clipTurn * first.pos[0];
            Vec3 here = now.pos[0];
            float low = 1e9f, clipLow = 1e9f;
            for (int i = 0; i < kNumParts; ++i) {
                low = std::min(low, now.pos[i].GetY());
                clipLow = std::min(clipLow, first.pos[i].GetY());
            }
            run.clipShift = Vec3(here.GetX() - at.GetX(), low - clipLow, here.GetZ() - at.GetZ());
        }
        if (e.params.integer("Physics") == 0)
            applySimMode(e.character, SimMode::CollisionOnly);
        break;
    }
    default:
        break;
    }
    mRunning[index] = std::move(run);
}

std::shared_ptr<const Clip> Simulator::clip(const std::string &path)
{
    if (path.empty())
        return nullptr;
    auto it = mClips.find(path);
    if (it != mClips.end())
        return it->second;
    auto c = std::make_shared<Clip>();
    std::shared_ptr<const Clip> loaded = loadBvhClip(standardCharacter(), path, *c) ? c : nullptr;
    mClips[path] = loaded;
    return loaded;
}

Pose Simulator::animationPose(const EventDef &e, const Running &run, float t) const
{
    Pose p = run.clip->sample(run.clipFrom + t * e.params.get("Speed", 1.0f), e.params.flag("Loop"));
    p.rootPos = run.clipTurn * p.rootPos + run.clipShift;
    p.local[0] = (run.clipTurn * p.local[0]).Normalized();
    // Eased in from wherever the character was.
    float blend = e.params.get("Blend in");
    if (blend > 0.0f && t < blend) {
        float w = smoothstep(t / blend);
        for (int i = 0; i < kNumParts; ++i)
            p.local[i] = slerp(run.blendFrom.local[i], p.local[i], w);
        p.rootPos = run.blendFrom.rootPos + (p.rootPos - run.blendFrom.rootPos) * w;
    }
    return p;
}

void Simulator::followClip(SimCharacter &ch, const Reflexes &rx, const EventDef &e, Running &run, Muscles &m,
                           float t, float dt, float weight)
{
    const CharacterDef &def = ch.def();
    Pose now = animationPose(e, run, t), soon = animationPose(e, run, t + dt);
    WorldPose a = forwardKinematics(def, now), b = forwardKinematics(def, soon);

    // Knocked well off the clip, the body stops being held to it and the muscles let go of it
    // over a moment, leaving the fall to the reflexes. Falling behind the clip on its own, say on
    // a sharp turn, is not a knock; it is pulled back on.
    Vec3 off = a.pos[0] - ch.pivot(Part::Pelvis);
    float turned = toRotationVector(a.rot[0] * ch.rotation(Part::Pelvis).Conjugated()).Length();
    bool jolted = rx.startle() > 0.1f || rx.impact() > 0.3f;
    if ((jolted && (off.Length() > 0.25f || turned > 0.6f)) || off.Length() > 0.8f)
        run.knocked = true;
    if (run.knocked)
        run.hold = std::max(0.0f, run.hold - dt / 0.3f);

    m.drivePose(now, kAllParts, e.params.get("Strength", 1.0f) * run.hold);

    float hold = e.params.get("Hold to clip") * run.hold * weight;
    if (hold <= 0.0f)
        return;
    // Every part is pulled toward where the clip has it, in proportion to its weight, with no more
    // than a firm hand could give; the pelvis is turned with it.
    constexpr float kOmega = 12.0f;
    for (int i = 0; i < kNumParts; ++i) {
        float mass = def.parts[i].mass;
        Part p = Part(i);
        Vec3 vel = (b.pos[i] - a.pos[i]) / dt;
        Vec3 force = ((a.pos[i] - ch.pivot(p)) * (kOmega * kOmega) + (vel - ch.velocity(p)) * (2.0f * kOmega)) * mass;
        float most = mass * 25.0f;
        if (force.Length() > most)
            force *= most / force.Length();
        ch.addForce(p, force * hold);
    }
    float inertia = ch.totalMass() * 0.12f;
    Vec3 spin = toRotationVector(b.rot[0] * a.rot[0].Conjugated()) / dt;
    Vec3 err = toRotationVector(a.rot[0] * ch.rotation(Part::Pelvis).Conjugated());
    Vec3 torque = (err * (kOmega * kOmega) + (spin - ch.angularVelocity(Part::Pelvis)) * (2.0f * kOmega)) * inertia;
    float most = ch.totalMass() * 4.5f;
    if (torque.Length() > most)
        torque *= most / torque.Length();
    ch.addTorque(Part::Pelvis, torque * hold);
}

void Simulator::stopEvent(int index)
{
    auto it = mRunning.find(index);
    if (it == mRunning.end())
        return;
    const EventDef &e = mScene.events[index];
    // An animation that runs out hands the body to physics, unless asked to hold or another clip
    // carries on.
    if (e.kind == EventKind::Animation && it->second.clip && e.params.integer("Physics") == 0 &&
        e.params.integer("When it ends") == 0 &&
        e.character < int(mChars.size()) && mModes[e.character] != SimMode::Full) {
        bool more = false;
        for (int i = 0; i < int(mScene.events.size()); ++i) {
            const EventDef &o = mScene.events[i];
            more |= i != index && o.kind == EventKind::Animation && o.character == e.character && o.activeAt(mFrame);
        }
        if (!more)
            applySimMode(e.character, SimMode::Full);
    }
    if (it->second.behaviour && e.character < int(mChars.size())) {
        BehaviourContext ctx{*mChars[e.character], *this, e.params, kAllParts, e.character};
        it->second.behaviour->stop(ctx);
    }
    for (auto &c : it->second.constraints)
        mWorld->system().RemoveConstraint(c);
    mRunning.erase(it);
}

void Simulator::applyForceEvent(const EventDef &e, int substep, int substeps)
{
    float strength = e.params.get("Strength", 12.0f);
    float elev = e.params.get("Elevation", 90.0f) * kDeg;
    float rot = e.params.get("Rotation", -90.0f) * kDeg;
    float accel = e.params.get("Relative acceleration", 0.2f);
    Vec3 dir(std::sin(elev) * std::cos(rot), std::cos(elev), std::sin(elev) * std::sin(rot));

    // Spread the impulse over the frame; positive relative acceleration ramps it up,
    // negative front-loads it.
    float total = 0, mine = 0;
    for (int i = 0; i < substeps; ++i) {
        float w = std::pow(float(i + 1) / float(substeps), accel * 3.0f);
        total += w;
        if (i == substep)
            mine = w;
    }
    float share = mine / total;
    const float impulsePerUnit = 9.0f; // N s per strength unit
    std::vector<JPH::BodyID> bodies;
    for (const ObjectRef &r : e.targets)
        for (JPH::BodyID id : objectBodies(r))
            bodies.push_back(id);
    if (bodies.empty())
        return;
    JPH::BodyInterface &bi = mWorld->system().GetBodyInterfaceNoLock();
    Vec3 j = dir * (strength * impulsePerUnit * share / float(bodies.size()));
    for (JPH::BodyID id : bodies)
        bi.AddImpulse(id, j);
}

void Simulator::applySever(const EventDef &e)
{
    int type = e.params.integer("Type");
    for (const ObjectRef &r : e.targets) {
        if (r.kind != ObjectRef::Kind::Character || r.index < 0 || r.index >= int(mChars.size()) || r.part <= 0)
            continue;
        SimCharacter &ch = *mChars[r.index];
        Part p = Part(r.part);
        auto children = [&](auto fn) { forEachDescendant(ch.def(), p, fn); };
        switch (type) {
        case 0:
            ch.sever(p, true);
            break;
        case 1:
            ch.sever(p, false);
            break;
        case 2:
            ch.sever(p, true);
            children([&](Part c) { ch.setPassive(c, true); });
            break;
        case 3:
            ch.setStiffnessEnabled(p, false);
            break;
        case 4:
            ch.setStiffnessEnabled(p, true);
            break;
        case 5:
            ch.setStiffnessEnabled(p, false);
            children([&](Part c) { ch.setStiffnessEnabled(c, false); });
            break;
        case 6:
            ch.setStiffnessEnabled(p, true);
            children([&](Part c) { ch.setStiffnessEnabled(c, true); });
            break;
        }
    }
}

void Simulator::applySimMode(int character, SimMode mode)
{
    if (mModes[character] == mode)
        return;
    bool wasFull = mModes[character] == SimMode::Full;
    mModes[character] = mode;
    if (wasFull != (mode == SimMode::Full))
        mChars[character]->setKinematic(mode != SimMode::Full);
}

void Simulator::applyGrab(float dt)
{
    if (!mGrab.active)
        return;
    std::vector<JPH::BodyID> bodies = objectBodies(mGrab.object);
    if (bodies.empty())
        return;
    JPH::BodyID id = bodies.front();
    JPH::BodyInterface &bi = mWorld->system().GetBodyInterfaceNoLock();
    if (bi.GetMotionType(id) != JPH::EMotionType::Dynamic)
        return;
    JPH::RVec3 pos;
    Quat rot;
    bi.GetPositionAndRotation(id, pos, rot);
    Vec3 point = Vec3(pos) + rot * mGrab.localPoint;
    Vec3 vel = bi.GetPointVelocity(id, JPH::RVec3(point));
    float mass = mGrab.object.kind == ObjectRef::Kind::Character ? 45.0f : objectMass(mGrab.object);
    float w = 9.0f * mGrab.strength;
    Vec3 f = ((mGrab.target - point) * (w * w) - vel * (2.0f * w)) * mass;
    float maxF = 4000.0f * mGrab.strength;
    if (f.Length() > maxF)
        f = f.Normalized() * maxF;
    bi.AddForce(id, f, JPH::RVec3(point));
    (void)dt;
}

bool Simulator::pick(Vec3 origin, Vec3 dir, ObjectRef &out, Vec3 &hitPoint, Vec3 &localPoint) const
{
    if (!mWorld)
        return false;
    JPH::RRayCast ray{JPH::RVec3(origin), dir * 200.0f};
    JPH::RayCastResult hit;
    if (!mWorld->system().GetNarrowPhaseQuery().CastRay(ray, hit))
        return false;
    JPH::BodyInterface &bi = mWorld->system().GetBodyInterfaceNoLock();
    BodyTag tag = BodyTag::unpack(bi.GetUserData(hit.mBodyID));
    if (tag.owner > 0) {
        out = ObjectRef{ObjectRef::Kind::Character, int(tag.owner) - 1, int(tag.part)};
    } else {
        auto it = std::find(mProps.begin(), mProps.end(), hit.mBodyID);
        if (it == mProps.end())
            return false;
        out = ObjectRef{ObjectRef::Kind::Prop, int(it - mProps.begin()), -1};
    }
    hitPoint = Vec3(ray.GetPointOnRay(hit.mFraction));
    JPH::RVec3 pos;
    Quat rot;
    bi.GetPositionAndRotation(hit.mBodyID, pos, rot);
    localPoint = rot.Conjugated() * (hitPoint - Vec3(pos));
    return true;
}

void Simulator::poke(const ObjectRef &r, Vec3 impulse, Vec3 at)
{
    std::vector<JPH::BodyID> bodies = objectBodies(r);
    if (!bodies.empty())
        mWorld->system().GetBodyInterface().AddImpulse(bodies.front(), impulse, JPH::RVec3(at));
}

SimCharacter *Simulator::character(int index)
{
    return index >= 0 && index < int(mChars.size()) ? mChars[index].get() : nullptr;
}

bool Simulator::objectState(const ObjectRef &ref, Vec3 &pos, Vec3 &vel) const
{
    if (ref.kind == ObjectRef::Kind::Character) {
        if (ref.index < 0 || ref.index >= int(mChars.size()))
            return false;
        const SimCharacter &ch = *mChars[ref.index];
        if (ref.part < 0) {
            pos = ch.centreOfMass();
            vel = ch.centreOfMassVelocity();
        } else {
            pos = ch.centreOfMass(Part(ref.part));
            vel = ch.velocity(Part(ref.part));
        }
        return true;
    }
    if (ref.index < 0 || ref.index >= int(mProps.size()))
        return false;
    JPH::BodyInterface &bi = mWorld->system().GetBodyInterfaceNoLock();
    pos = Vec3(bi.GetCenterOfMassPosition(mProps[ref.index]));
    vel = bi.GetLinearVelocity(mProps[ref.index]);
    return true;
}

float Simulator::objectMass(const ObjectRef &ref) const
{
    if (ref.kind == ObjectRef::Kind::Character) {
        if (ref.index < 0 || ref.index >= int(mChars.size()))
            return 0;
        return ref.part < 0 ? mChars[ref.index]->totalMass() : mChars[ref.index]->mass(Part(ref.part));
    }
    if (ref.index < 0 || ref.index >= int(mScene.props.size()) || !mScene.props[ref.index].dynamic)
        return 0;
    return mScene.props[ref.index].mass;
}

std::vector<JPH::BodyID> Simulator::objectBodies(const ObjectRef &ref) const
{
    std::vector<JPH::BodyID> out;
    if (ref.kind == ObjectRef::Kind::Character) {
        if (ref.index < 0 || ref.index >= int(mChars.size()))
            return out;
        if (ref.part >= 0) {
            out.push_back(mChars[ref.index]->body(Part(ref.part)));
        } else {
            for (int i = 0; i < kNumParts; ++i)
                out.push_back(mChars[ref.index]->body(Part(i)));
        }
    } else if (ref.index >= 0 && ref.index < int(mProps.size())) {
        out.push_back(mProps[ref.index]);
    }
    return out;
}

FrameState Simulator::capture() const
{
    FrameState fs;
    for (const auto &ch : mChars) {
        WorldPose w = ch->worldPose();
        std::array<BodyXform, kNumParts> parts;
        for (int i = 0; i < kNumParts; ++i)
            parts[i] = {w.pos[i], w.rot[i]};
        fs.characters.push_back(parts);
    }
    JPH::BodyInterface &bi = mWorld->system().GetBodyInterfaceNoLock();
    for (JPH::BodyID id : mProps) {
        JPH::RVec3 pos;
        Quat rot;
        bi.GetPositionAndRotation(id, pos, rot);
        fs.props.push_back({Vec3(pos), rot});
    }
    return fs;
}

} // namespace rd
