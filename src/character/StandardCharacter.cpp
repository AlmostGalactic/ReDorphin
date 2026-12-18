#include "character/StandardCharacter.h"

namespace rd {

namespace {

ShapeDef capsule(Vec3 a, Vec3 b, float r)
{
    ShapeDef s;
    s.type = ShapeType::Capsule;
    s.a = a;
    s.b = b;
    s.radius = r;
    return s;
}

ShapeDef box(Vec3 centre, Vec3 half)
{
    ShapeDef s;
    s.type = ShapeType::Box;
    s.a = centre;
    s.halfExtent = half;
    return s;
}

ShapeDef sphere(Vec3 centre, float r)
{
    ShapeDef s;
    s.type = ShapeType::Sphere;
    s.a = centre;
    s.radius = r;
    return s;
}

struct Limits {
    float twistMin, twistMax, yMin, yMax, zMin, zMax;
};

JointDef joint(Vec3 twist, Vec3 plane, Limits l, float torque, float damping, Quat offset = Quat::sIdentity())
{
    JointDef j;
    j.twistAxis = twist.Normalized();
    j.planeAxis = (plane - j.twistAxis * plane.Dot(j.twistAxis)).Normalized();
    j.parentFrameOffset = offset;
    j.twistMin = l.twistMin;
    j.twistMax = l.twistMax;
    j.swingYMin = l.yMin;
    j.swingYMax = l.yMax;
    j.swingZMin = l.zMin;
    j.swingZMax = l.zMax;
    j.maxTorque = torque;
    j.passiveDamping = damping;
    return j;
}

Vec3 mirrorVec(Vec3 v)
{
    return Vec3(-v.GetX(), v.GetY(), v.GetZ());
}

// Builds the right-hand side from the left. Reflection flips the sense of rotations about the
// mirrored twist and plane axes, while the derived Z axis keeps its sense.
PartDef mirrorPartDef(const PartDef &l, const std::string &name, const std::string &jointName, int parent)
{
    PartDef r = l;
    r.name = name;
    r.jointName = jointName;
    r.parent = parent;
    r.pivot = mirrorVec(l.pivot);
    for (ShapeDef &s : r.shapes) {
        s.a = mirrorVec(s.a);
        s.b = mirrorVec(s.b);
    }
    JointDef &j = r.joint;
    j.twistAxis = mirrorVec(l.joint.twistAxis);
    j.planeAxis = mirrorVec(l.joint.planeAxis);
    j.twistMin = -l.joint.twistMax;
    j.twistMax = -l.joint.twistMin;
    j.swingYMin = -l.joint.swingYMax;
    j.swingYMax = -l.joint.swingYMin;
    Quat q = l.joint.parentFrameOffset;
    j.parentFrameOffset = Quat(q.GetX(), -q.GetY(), -q.GetZ(), q.GetW());
    return r;
}

CharacterDef build()
{
    CharacterDef c;
    c.name = "Standard Simulation Character";
    c.height = 1.80f;
    auto &P = c.parts;
    const Vec3 up = Vec3::sAxisY();
    const Vec3 left = Vec3::sAxisX();
    const Vec3 down = -up;

    auto set = [&](Part p, const char *jointName, Part parent, Vec3 pivot, float mass, std::vector<ShapeDef> shapes,
                   JointDef j) {
        PartDef &d = P[idx(p)];
        d.name = partName(p);
        d.jointName = jointName;
        d.parent = parent == Part::Count ? -1 : idx(parent);
        d.pivot = pivot;
        d.mass = mass;
        d.shapes = std::move(shapes);
        d.joint = j;
    };

    set(Part::Pelvis, "Root", Part::Count, Vec3(0, 0.98f, 0), 8.9f,
        {capsule(Vec3(-0.075f, -0.03f, -0.01f), Vec3(0.075f, -0.03f, -0.01f), 0.10f)}, JointDef{});

    set(Part::LowerSpine, "LowerSpineJoint", Part::Pelvis, Vec3(0, 1.04f, -0.01f), 6.5f,
        {capsule(Vec3(-0.06f, 0.06f, 0), Vec3(0.06f, 0.06f, 0), 0.095f)},
        joint(up, left, {-0.15f, 0.15f, -0.35f, 0.50f, -0.30f, 0.30f}, 320, 4));
    set(Part::MiddleSpine, "MiddleSpineJoint", Part::LowerSpine, Vec3(0, 1.16f, -0.01f), 6.5f,
        {capsule(Vec3(-0.065f, 0.07f, 0), Vec3(0.065f, 0.07f, 0), 0.10f)},
        joint(up, left, {-0.30f, 0.30f, -0.25f, 0.40f, -0.25f, 0.25f}, 300, 4));
    set(Part::UpperSpine, "UpperSpineJoint", Part::MiddleSpine, Vec3(0, 1.29f, -0.01f), 9.8f,
        {capsule(Vec3(-0.05f, 0.09f, 0), Vec3(0.05f, 0.09f, 0), 0.115f)},
        joint(up, left, {-0.35f, 0.35f, -0.20f, 0.30f, -0.20f, 0.20f}, 260, 4));
    set(Part::Neck, "LowerNeckJoint", Part::UpperSpine, Vec3(0, 1.50f, -0.01f), 1.0f,
        {capsule(Vec3(0, 0.02f, 0), Vec3(0, 0.07f, 0.005f), 0.05f)},
        joint(up, left, {-0.60f, 0.60f, -0.60f, 0.60f, -0.50f, 0.50f}, 70, 1));
    set(Part::Head, "UpperNeckJoint", Part::Neck, Vec3(0, 1.58f, 0), 5.5f, {sphere(Vec3(0, 0.10f, 0.02f), 0.105f)},
        joint(up, left, {-0.70f, 0.70f, -0.50f, 0.40f, -0.30f, 0.30f}, 45, 1));

    // Clavicle: twist along the collar bone, Y = retraction(+)/protraction(-), Z = elevation(+).
    set(Part::LeftShoulder, "LeftClavicleJoint", Part::UpperSpine, Vec3(0.03f, 1.46f, -0.01f), 1.5f,
        {capsule(Vec3(0.02f, 0, 0), Vec3(0.13f, -0.01f, 0), 0.04f)},
        joint(left, up, {-0.20f, 0.20f, -0.35f, 0.25f, -0.15f, 0.50f}, 110, 2));
    P[idx(Part::LeftShoulder)].joint.springiness = 0.5f;

    // Shoulder: limits are centred on an arm pointing forward, out and down. In limit space the
    // rest pose sits at Y = +0.6 (behind centre) and Z = -0.7 (inside centre).
    Quat shoulderCentre = Quat::sRotation(Vec3::sAxisZ(), 0.7f) * Quat::sRotation(Vec3::sAxisX(), -0.6f);
    set(Part::LeftUpperArm, "LeftShoulderJoint", Part::LeftShoulder, Vec3(0.18f, 1.44f, -0.01f), 2.2f,
        {capsule(Vec3(0, -0.03f, 0), Vec3(0.025f, -0.26f, 0), 0.042f)},
        joint(Vec3(0.025f, -0.23f, 0), left, {-1.20f, 1.20f, -2.00f, 1.50f, -1.20f, 1.70f}, 130, 1.5f,
              shoulderCentre));
    P[idx(Part::LeftUpperArm)].joint.springiness = 0.4f;

    // Elbow: twist about the flexion axis (+ = forearm forward), Y = pronation about the forearm.
    set(Part::LeftForearm, "LeftElbowJoint", Part::LeftUpperArm, Vec3(0.205f, 1.15f, -0.01f), 1.3f,
        {capsule(Vec3(0, -0.02f, 0), Vec3(0.015f, -0.24f, 0), 0.036f)},
        joint(-left, Vec3(0.015f, -0.26f, 0), {-0.03f, 2.50f, -1.20f, 1.20f, -0.05f, 0.05f}, 85, 1));
    P[idx(Part::LeftForearm)].joint.springiness = 0.12f;

    // Wrist: twist along the hand, Y about forward = flexion(-)/extension(+), Z = deviation.
    set(Part::LeftHand, "LeftWristJoint", Part::LeftForearm, Vec3(0.22f, 0.89f, -0.01f), 0.5f,
        {box(Vec3(0.005f, -0.085f, 0), Vec3(0.016f, 0.085f, 0.045f))},
        joint(down, Vec3::sAxisZ(), {-0.20f, 0.20f, -1.20f, 1.00f, -0.40f, 0.40f}, 25, 0.4f));
    P[idx(Part::LeftHand)].joint.springiness = 0.08f;

    // Hip: Y = extension(+)/flexion(-), Z = abduction(+). Centred on a leg flexed forward 0.8 rad.
    Quat hipCentre = Quat::sRotation(Vec3::sAxisX(), -0.8f);
    set(Part::LeftUpperLeg, "LeftHipJoint", Part::Pelvis, Vec3(0.09f, 0.93f, 0), 11.3f,
        {capsule(Vec3(0, -0.05f, 0), Vec3(0.005f, -0.40f, 0), 0.07f)},
        joint(down, left, {-0.60f, 0.60f, -1.25f, 1.15f, -0.35f, 0.80f}, 380, 5, hipCentre));

    // Knee: twist about the flexion axis (+ = shin backward).
    set(Part::LeftLowerLeg, "LeftKneeJoint", Part::LeftUpperLeg, Vec3(0.095f, 0.50f, 0), 3.5f,
        {capsule(Vec3(0, -0.04f, 0), Vec3(0.005f, -0.36f, 0), 0.05f)},
        joint(left, down, {-0.02f, 2.40f, -0.10f, 0.10f, -0.03f, 0.03f}, 320, 4));

    // Ankle: twist about the lateral axis (+ = plantar flexion), Y = toe in/out, Z = inversion.
    set(Part::LeftFoot, "LeftAnkleJoint", Part::LeftLowerLeg, Vec3(0.10f, 0.09f, 0), 1.1f,
        {box(Vec3(0, -0.055f, 0.06f), Vec3(0.045f, 0.035f, 0.125f))},
        joint(left, down, {-0.55f, 0.75f, -0.25f, 0.25f, -0.30f, 0.30f}, 220, 3));

    const struct {
        Part l, r;
        const char *jointName;
        Part rParent;
    } mirrors[] = {
        {Part::LeftShoulder, Part::RightShoulder, "RightClavicleJoint", Part::UpperSpine},
        {Part::LeftUpperArm, Part::RightUpperArm, "RightShoulderJoint", Part::RightShoulder},
        {Part::LeftForearm, Part::RightForearm, "RightElbowJoint", Part::RightUpperArm},
        {Part::LeftHand, Part::RightHand, "RightWristJoint", Part::RightForearm},
        {Part::LeftUpperLeg, Part::RightUpperLeg, "RightHipJoint", Part::Pelvis},
        {Part::LeftLowerLeg, Part::RightLowerLeg, "RightKneeJoint", Part::RightUpperLeg},
        {Part::LeftFoot, Part::RightFoot, "RightAnkleJoint", Part::RightLowerLeg},
    };
    for (const auto &m : mirrors)
        P[idx(m.r)] = mirrorPartDef(P[idx(m.l)], partName(m.r), m.jointName, idx(m.rParent));

    c.noCollide = {
        {Part::UpperSpine, Part::LeftUpperArm},  {Part::UpperSpine, Part::RightUpperArm},
        {Part::MiddleSpine, Part::LeftUpperArm}, {Part::MiddleSpine, Part::RightUpperArm},
        {Part::Neck, Part::LeftShoulder},        {Part::Neck, Part::RightShoulder},
        {Part::Head, Part::UpperSpine},          {Part::LowerSpine, Part::LeftUpperLeg},
        {Part::LowerSpine, Part::RightUpperLeg}, {Part::LeftShoulder, Part::RightShoulder},
        {Part::Pelvis, Part::LeftLowerLeg},      {Part::Pelvis, Part::RightLowerLeg},
    };
    return c;
}

} // namespace

const CharacterDef &standardCharacter()
{
    static const CharacterDef def = build();
    return def;
}

float bodyScale(const CharacterDef &def)
{
    return def.height / standardCharacter().height;
}

} // namespace rd
