#include "sim/Scene.h"

#include "character/Rig.h"

#include <algorithm>

namespace rd {

Scene Scene::makeDefault()
{
    Scene s;
    s.characters.push_back(CharacterInstance{});
    EventDef balance = makeEvent(EventKind::Behaviour, 0, 1, "Balance");
    balance.end = s.frames - 1;
    s.events.push_back(balance);
    return s;
}

Pose Scene::initialPose(int character) const
{
    const CharacterInstance &c = characters[character];
    std::shared_ptr<const CharacterDef> body = characterDefFor(c.rig);
    const CharacterDef &def = *body;
    Pose p = c.pose;
    Quat yaw = Quat::sRotation(Vec3::sAxisY(), c.yaw);
    p.local[0] = (yaw * c.pose.local[0]).Normalized();
    p.rootPos = Vec3::sZero();

    // Drop the character so its lowest point rests on the ground (or at the given height).
    WorldPose w = forwardKinematics(def, p);
    float lowest = 1e9f;
    for (int i = 0; i < kNumParts; ++i) {
        for (const ShapeDef &sh : def.parts[i].shapes) {
            auto consider = [&](Vec3 local, float r) {
                Vec3 wpos = w.pointOn(def, Part(i), def.parts[i].pivot + local);
                lowest = std::min(lowest, wpos.GetY() - r);
            };
            if (sh.type == ShapeType::Box) {
                for (int corner = 0; corner < 8; ++corner) {
                    Vec3 sign(corner & 1 ? 1.0f : -1.0f, corner & 2 ? 1.0f : -1.0f, corner & 4 ? 1.0f : -1.0f);
                    consider(sh.a + sh.halfExtent * sign, 0.0f);
                }
            } else {
                consider(sh.a, sh.radius);
                if (sh.type == ShapeType::Capsule)
                    consider(sh.b, sh.radius);
            }
        }
    }
    p.rootPos = Vec3(c.position.GetX(), c.position.GetY() - lowest + 0.002f, c.position.GetZ());
    return p;
}

std::string Scene::objectName(const ObjectRef &r) const
{
    if (r.kind == ObjectRef::Kind::Prop)
        return r.index >= 0 && r.index < int(props.size()) ? props[r.index].name : "?";
    if (r.index < 0 || r.index >= int(characters.size()))
        return "?";
    if (r.part < 0)
        return characters[r.index].name;
    return characters[r.index].name + "." + partName(Part(r.part));
}

} // namespace rd
