#pragma once

#include "anim/Clip.h"
#include "behaviours/Behaviour.h"
#include "behaviours/Reflexes.h"
#include "sim/Scene.h"

#include <Jolt/Physics/Constraints/Constraint.h>

#include <map>
#include <memory>

namespace rd {

struct BodyXform {
    Vec3 pos = Vec3::sZero();
    Quat rot = Quat::sIdentity();
};

struct FrameState {
    std::vector<std::array<BodyXform, kNumParts>> characters;
    std::vector<BodyXform> props;
    std::vector<DebugShape> debug;
};

// A spring the user attaches to a body with the mouse in live mode.
struct Grab {
    bool active = false;
    ObjectRef object;
    Vec3 localPoint = Vec3::sZero(); // in the body's frame
    Vec3 target = Vec3::sZero();
    float strength = 1.0f;
};

// Runs a scene: builds the physics world, fires timeline events and fills the frame buffer.
class Simulator : public BehaviourWorld {
public:
    Simulator();
    ~Simulator() override;

    void reset(const Scene &scene);
    // Simulates from the current frame to the next and stores it.
    void stepFrame();
    // Simulates without a timeline limit (live mode); events still fire by frame number.
    int frame() const { return mFrame; }
    const std::vector<FrameState> &frames() const { return mFrames; }
    const Scene &scene() const { return mScene; }
    bool atEnd() const { return mFrame >= mScene.frames; }

    void setGrab(const Grab &g) { mGrab = g; }
    const Grab &grab() const { return mGrab; }
    // Body hit by a ray from the current physics state; used for picking in live mode.
    bool pick(Vec3 origin, Vec3 dir, ObjectRef &out, Vec3 &hitPoint, Vec3 &localPoint) const;
    // One-off impulse, e.g. the "poke" tool.
    void poke(const ObjectRef &r, Vec3 impulse, Vec3 at);

    SimCharacter *character(int index) override;
    bool objectState(const ObjectRef &ref, Vec3 &pos, Vec3 &vel) const override;
    float objectMass(const ObjectRef &ref) const override;
    PhysicsWorld &physics() override { return *mWorld; }
    std::vector<JPH::BodyID> objectBodies(const ObjectRef &ref) const override;

    float simulatedSeconds() const;
    double lastStepMs() const { return mLastStepMs; }

private:
    struct Running {
        std::unique_ptr<Behaviour> behaviour;
        bool started = false;
        int endedAt = -1; // frame the event ended on while its muscles fade out
        std::vector<JPH::Ref<JPH::Constraint>> constraints;
        Pose capturedPose;
        // Animation events: the clip, turned and moved to where it plays.
        std::shared_ptr<const Clip> clip;
        Quat clipTurn = Quat::sIdentity();
        Vec3 clipShift = Vec3::sZero();
        float clipFrom = 0.0f;  // seconds into the clip the event starts at
        Pose blendFrom;         // the character's pose when the event started
        float hold = 1.0f; // how much the body is still held on the clip; gone once knocked away
        bool knocked = false;
    };

    std::shared_ptr<const Clip> clip(const std::string &path);
    // The pose an animation event has the character in, `t` seconds after it started.
    Pose animationPose(const EventDef &e, const Running &run, float t) const;
    void followClip(SimCharacter &ch, const Reflexes &rx, const EventDef &e, Running &run, Muscles &m, float t,
                    float dt, float weight);

    void startEvent(int index);
    void stopEvent(int index);
    void applyForceEvent(const EventDef &e, int substep, int substeps);
    void applySever(const EventDef &e);
    void applySimMode(int character, SimMode mode);
    void driveCharacters(float dt, float frameTime, std::vector<DebugShape> &debug);
    void applyGrab(float dt);
    FrameState capture() const;

    Scene mScene;
    std::unique_ptr<PhysicsWorld> mWorld;
    std::vector<std::shared_ptr<const CharacterDef>> mDefs; // outlive the characters built on them
    std::vector<std::unique_ptr<SimCharacter>> mChars;
    std::vector<JPH::BodyID> mProps;
    std::vector<SimMode> mModes;
    std::vector<Reflexes> mReflexes;
    std::map<int, Running> mRunning;
    std::map<std::string, std::shared_ptr<const Clip>> mClips; // by path; null if it would not load
    std::vector<FrameState> mFrames;
    int mFrame = 0;
    Grab mGrab;
    double mLastStepMs = 0;
};

} // namespace rd
