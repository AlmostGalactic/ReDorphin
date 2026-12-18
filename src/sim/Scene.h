#pragma once

#include "character/Pose.h"
#include "sim/Events.h"
#include "sim/PhysicsWorld.h"

namespace rd {

struct SceneSettings {
    int frameRate = 60;         // frames stored in the frame buffer per second
    int simulationRate = 120;   // physics steps per second
    int solverIterations = 24;
    Vec3 gravity = Vec3(0, -9.81f, 0);
    bool groundPlane = true;
    Material groundMaterial = Material::Default;
    float strengthScale = 1.0f; // global muscle strength multiplier
};

struct CharacterInstance {
    std::string name = "Character";
    std::string rig; // custom character file; empty for the standard character
    Vec3 position = Vec3::sZero(); // where the pelvis is placed horizontally; height comes from the pose
    float yaw = 0.0f;              // radians about +Y; 0 faces +Z
    Pose pose = relaxedStandingPose();
    Vec3 velocity = Vec3::sZero();
    Material material = Material::Skin;
    float muscleTone = 0.08f;      // resting stiffness when no behaviour drives a joint
    float muscleDamping = 0.4f;    // fraction of critical damping for what each limb swings
    float startle = 0.5f;          // how hard a sudden jolt makes the character flinch
    uint32_t colour = 0xffe6e6e6;
    uint32_t trimColour = 0xffe0a47e; // joint rings on the mannequin
};

struct PropInstance {
    std::string name = "Prop";
    ShapeType shape = ShapeType::Box;
    Vec3 size = Vec3(0.25f, 0.25f, 0.25f); // box: half extents; sphere: radius in x; capsule: radius x, half height y
    Vec3 position = Vec3(0, 0.25f, 1.0f);
    Quat rotation = Quat::sIdentity();
    bool dynamic = false;
    float mass = 10.0f;
    Vec3 velocity = Vec3::sZero();
    Material material = Material::Default;
    uint32_t colour = 0xff9a9a9a;
};

struct Scene {
    SceneSettings settings;
    std::vector<CharacterInstance> characters;
    std::vector<PropInstance> props;
    std::vector<EventDef> events;
    int frames = 300; // timeline length
    std::string notes;

    static Scene makeDefault();
    // Initial world pose of a character, standing on the ground.
    Pose initialPose(int character) const;
    std::string objectName(const ObjectRef &r) const;
};

} // namespace rd
