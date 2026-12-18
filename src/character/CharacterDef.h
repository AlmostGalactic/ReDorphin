#pragma once

#include "core/MathUtil.h"

#include <array>
#include <string>
#include <vector>

namespace rd {

// The standard character has one rigid body ("mass object") per articulated joint, the same
// twenty that a full-body active ragdoll needs.
enum class Part : int {
    Pelvis,
    LowerSpine,
    MiddleSpine,
    UpperSpine,
    Neck,
    Head,
    LeftShoulder,
    LeftUpperArm,
    LeftForearm,
    LeftHand,
    RightShoulder,
    RightUpperArm,
    RightForearm,
    RightHand,
    LeftUpperLeg,
    LeftLowerLeg,
    LeftFoot,
    RightUpperLeg,
    RightLowerLeg,
    RightFoot,
    Count
};

constexpr int kNumParts = int(Part::Count);
inline int idx(Part p) { return int(p); }

enum class Side { Left, Right };

struct Limb {
    Part shoulderOrHip;
    Part upper;
    Part lower;
    Part end;
};

Limb armOf(Side s);
Limb legOf(Side s);
Side sideOf(Part p);
bool isArm(Part p);
bool isLeg(Part p);
bool isSpineOrHead(Part p);
Part mirrorPart(Part p);

enum class ShapeType { Capsule, Box, Sphere };

// Collision volume in body space. Bodies sit at their joint pivot with identity rotation in
// the rest pose, so body space and world space have the same axes at rest.
struct ShapeDef {
    ShapeType type = ShapeType::Capsule;
    Vec3 a = Vec3::sZero();       // capsule start / box or sphere centre
    Vec3 b = Vec3::sZero();       // capsule end
    Vec3 halfExtent = Vec3::sZero();
    float radius = 0.0f;
};

struct JointDef {
    // Constraint frame at rest, in world space. X is the twist axis.
    Vec3 twistAxis = Vec3::sAxisY();
    Vec3 planeAxis = Vec3::sAxisX();
    // Rotation applied to the parent side of the frame so that limits can be centred on the
    // middle of the useful range instead of the rest pose (shoulders mostly).
    Quat parentFrameOffset = Quat::sIdentity();
    float twistMin = 0, twistMax = 0;
    float swingYMin = 0, swingYMax = 0;
    float swingZMin = 0, swingZMax = 0;
    float maxTorque = 100.0f;     // N m at full strength
    // Spring stiffness relative to strength. Light limbs on strong joints would otherwise snap to
    // their targets like servos, with none of the lag and give of the heavier body.
    float springiness = 1.0f;
    float passiveDamping = 2.0f;  // N m of viscous-like resistance when not driven
};

struct PartDef {
    std::string name;      // mass object name, e.g. "LeftUpperArmMass"
    std::string jointName; // e.g. "LeftShoulderJoint"
    int parent = -1;
    Vec3 pivot = Vec3::sZero(); // joint position at rest (world, character at origin facing +Z)
    float mass = 1.0f;
    std::vector<ShapeDef> shapes;
    JointDef joint;
};

struct CharacterDef {
    std::string name;
    std::array<PartDef, kNumParts> parts;
    // Pairs of parts that never collide with each other (beyond parent/child).
    std::vector<std::pair<Part, Part>> noCollide;
    Vec3 headTopOffset = Vec3(0, 0.22f, 0);
    float height = 1.8f;

    const PartDef &part(Part p) const { return parts[idx(p)]; }
    float totalMass() const;
    // Rest position of a point that sits `length` along the end of a limb (finger tips, toes).
    Vec3 endEffectorRest(Part p) const;
};

const char *partName(Part p);
bool partFromName(const std::string &name, Part &out);

} // namespace rd
