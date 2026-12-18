#include "character/Rig.h"

#include "character/StandardCharacter.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>

namespace rd {

namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;

constexpr float kPi = 3.14159265f;

// The part each part's bone runs to, which sets its direction and length.
int boneChild(int p)
{
    switch (Part(p)) {
    case Part::Pelvis:
        return idx(Part::LowerSpine);
    case Part::LowerSpine:
        return idx(Part::MiddleSpine);
    case Part::MiddleSpine:
        return idx(Part::UpperSpine);
    case Part::UpperSpine:
        return idx(Part::Neck);
    case Part::Neck:
        return idx(Part::Head);
    case Part::LeftShoulder:
    case Part::RightShoulder:
    case Part::LeftUpperArm:
    case Part::RightUpperArm:
    case Part::LeftForearm:
    case Part::RightForearm:
    case Part::LeftUpperLeg:
    case Part::RightUpperLeg:
    case Part::LeftLowerLeg:
    case Part::RightLowerLeg:
        return p + 1;
    default:
        return -1;
    }
}

float heightScale(const RigFrames &f)
{
    const CharacterDef &s = standardCharacter();
    float span = f.restPivot[idx(Part::Head)].GetY() - f.restPivot[idx(Part::LeftFoot)].GetY();
    float stdSpan = s.part(Part::Head).pivot.GetY() - s.part(Part::LeftFoot).pivot.GetY();
    return std::clamp(span / stdSpan, 0.1f, 20.0f);
}

float volume(const ShapeDef &s)
{
    switch (s.type) {
    case ShapeType::Capsule:
        return kPi * s.radius * s.radius * ((s.b - s.a).Length() + 4.0f / 3.0f * s.radius);
    case ShapeType::Sphere:
        return 4.0f / 3.0f * kPi * s.radius * s.radius * s.radius;
    case ShapeType::Box:
        return 8.0f * s.halfExtent.GetX() * s.halfExtent.GetY() * s.halfExtent.GetZ();
    }
    return 0.0f;
}

bool sameKinds(const std::vector<ShapeDef> &a, const std::vector<ShapeDef> &b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].type != b[i].type)
            return false;
    return true;
}

json vec(Vec3 v) { return json::array({v.GetX(), v.GetY(), v.GetZ()}); }

Vec3 vec(const json &j, Vec3 fallback = Vec3::sZero())
{
    if (!j.is_array() || j.size() != 3)
        return fallback;
    return Vec3(j[0].get<float>(), j[1].get<float>(), j[2].get<float>());
}

const char *shapeName(ShapeType t)
{
    return t == ShapeType::Capsule ? "capsule" : t == ShapeType::Sphere ? "sphere" : "box";
}

} // namespace

RigFrames rigFrames(const Rig &rig)
{
    const CharacterDef &s = standardCharacter();
    RigFrames f;
    f.rotation.fill(Quat::sIdentity());
    auto aim = [&](Part p, Part child) {
        Vec3 d = rig.joints[idx(child)] - rig.joints[idx(p)];
        Vec3 want = s.part(child).pivot - s.part(p).pivot;
        if (d.LengthSq() < 1e-10f)
            return Quat::sIdentity();
        return Quat::sFromTo(d.Normalized(), want.Normalized());
    };
    for (Side side : {Side::Left, Side::Right}) {
        Limb arm = armOf(side), leg = legOf(side);
        f.rotation[idx(arm.shoulderOrHip)] = aim(arm.shoulderOrHip, arm.upper);
        f.rotation[idx(arm.upper)] = aim(arm.upper, arm.lower);
        f.rotation[idx(arm.lower)] = aim(arm.lower, arm.end);
        f.rotation[idx(arm.end)] = f.rotation[idx(arm.lower)];
        f.rotation[idx(leg.upper)] = aim(leg.upper, leg.lower);
        f.rotation[idx(leg.lower)] = aim(leg.lower, leg.end);
    }
    f.restPivot[0] = rig.joints[0];
    for (int i = 1; i < kNumParts; ++i) {
        int parent = s.parts[i].parent;
        f.restPivot[i] = f.restPivot[parent] + f.rotation[parent] * (rig.joints[i] - rig.joints[parent]);
    }
    return f;
}

std::array<Vec3, kNumParts> guessJoints(float height, float groundY, bool armsOut)
{
    const CharacterDef &s = standardCharacter();
    float k = height / s.height;
    std::array<Vec3, kNumParts> j;
    for (int i = 0; i < kNumParts; ++i)
        j[i] = s.parts[i].pivot * k + Vec3(0, groundY, 0);
    if (armsOut) {
        for (Side side : {Side::Left, Side::Right}) {
            Limb arm = armOf(side);
            Vec3 out(side == Side::Left ? 1.0f : -1.0f, 0, 0);
            float upper = (s.part(arm.lower).pivot - s.part(arm.upper).pivot).Length() * k;
            float lower = (s.part(arm.end).pivot - s.part(arm.lower).pivot).Length() * k;
            j[idx(arm.lower)] = j[idx(arm.upper)] + out * upper;
            j[idx(arm.end)] = j[idx(arm.lower)] + out * lower;
        }
    }
    return j;
}

std::array<std::vector<ShapeDef>, kNumParts> defaultShapes(const Rig &rig)
{
    const CharacterDef &s = standardCharacter();
    RigFrames f = rigFrames(rig);
    float k = heightScale(f);
    std::array<std::vector<ShapeDef>, kNumParts> out;
    for (int i = 0; i < kNumParts; ++i) {
        int child = boneChild(i);
        Vec3 dir = Vec3::sAxisY();
        float stretch = k;
        if (child >= 0) {
            Vec3 bone = s.parts[child].pivot - s.parts[i].pivot;
            dir = bone.Normalized();
            float len = (f.restPivot[child] - f.restPivot[i]).Length();
            stretch = len / bone.Length();
        }
        // Along the bone the shape follows the new bone length, across it the overall scale.
        auto map = [&](Vec3 v) {
            Vec3 along = dir * v.Dot(dir);
            return along * stretch + (v - along) * k;
        };
        for (ShapeDef sh : s.parts[i].shapes) {
            sh.a = map(sh.a);
            sh.b = map(sh.b);
            sh.halfExtent = sh.halfExtent * k;
            sh.radius *= k;
            out[i].push_back(sh);
        }
    }
    return out;
}

CharacterDef buildCharacterDef(const Rig &rig)
{
    const CharacterDef &s = standardCharacter();
    CharacterDef d = s;
    d.name = rig.name;
    RigFrames f = rigFrames(rig);
    float k = heightScale(f);
    auto fallback = defaultShapes(rig);
    for (int i = 0; i < kNumParts; ++i) {
        d.parts[i].pivot = f.restPivot[i];
        d.parts[i].shapes = sameKinds(rig.shapes[i], s.parts[i].shapes) ? rig.shapes[i] : fallback[i];
    }
    d.height = s.height * k;
    d.headTopOffset = s.headTopOffset * k;

    // Heavier where the body is bigger than the standard one, within reason, and scaled to the
    // whole body's mass.
    float total = 0.0f;
    for (int i = 0; i < kNumParts; ++i) {
        float v = 0.0f, sv = 0.0f;
        for (const ShapeDef &sh : d.parts[i].shapes)
            v += volume(sh);
        for (const ShapeDef &sh : s.parts[i].shapes)
            sv += volume(sh);
        d.parts[i].mass = s.parts[i].mass * std::clamp(v / std::max(sv, 1e-9f), 0.3f, 3.0f);
        total += d.parts[i].mass;
    }
    float mass = std::max(rig.mass, 1.0f);
    for (PartDef &p : d.parts)
        p.mass *= mass / total;

    // Muscles hold up a body of this weight and size as the standard ones hold up theirs.
    float torque = std::max(rig.strength, 0.0f) * (mass / s.totalMass()) * k;
    for (PartDef &p : d.parts) {
        p.joint.maxTorque *= torque;
        p.joint.passiveDamping *= torque;
    }
    return d;
}

bool saveRig(const Rig &rig, const std::string &path, std::string *error)
{
    const CharacterDef &s = standardCharacter();
    json j;
    j["name"] = rig.name;
    std::string model = rig.model;
    if (!model.empty()) {
        std::error_code ec;
        fs::path rel = fs::relative(fs::path(model), fs::path(path).parent_path(), ec);
        if (!ec && !rel.empty())
            model = rel.generic_string();
    }
    j["model"] = {{"file", model},
                  {"scale", rig.modelScale},
                  {"yaw", rig.modelYaw},
                  {"zUp", rig.modelZUp},
                  {"offset", vec(rig.modelOffset)}};
    json joints, shapes;
    for (int i = 0; i < kNumParts; ++i) {
        joints[s.parts[i].jointName] = vec(rig.joints[i]);
        json list = json::array();
        for (const ShapeDef &sh : rig.shapes[i]) {
            json js = {{"type", shapeName(sh.type)}, {"a", vec(sh.a)}};
            if (sh.type == ShapeType::Capsule)
                js["b"] = vec(sh.b);
            if (sh.type == ShapeType::Box)
                js["halfExtent"] = vec(sh.halfExtent);
            else
                js["radius"] = sh.radius;
            list.push_back(js);
        }
        if (!list.empty())
            shapes[s.parts[i].jointName] = list;
    }
    j["joints"] = joints;
    j["shapes"] = shapes;
    j["mass"] = rig.mass;
    j["strength"] = rig.strength;

    std::ofstream out(path, std::ios::binary);
    if (!out) {
        if (error)
            *error = "cannot write " + path;
        return false;
    }
    out << j.dump(2) << "\n";
    return bool(out);
}

bool loadRig(Rig &rig, const std::string &path, std::string *error)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error)
            *error = "cannot read " + path;
        return false;
    }
    json j = json::parse(in, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
        if (error)
            *error = path + " is not a rig file";
        return false;
    }
    const CharacterDef &s = standardCharacter();
    Rig r;
    r.name = j.value("name", r.name);
    if (j.contains("model")) {
        const json &m = j["model"];
        r.model = m.value("file", std::string());
        if (!r.model.empty() && fs::path(r.model).is_relative())
            r.model = (fs::path(path).parent_path() / r.model).lexically_normal().string();
        r.modelScale = m.value("scale", 1.0f);
        r.modelYaw = m.value("yaw", 0.0f);
        r.modelZUp = m.value("zUp", false);
        r.modelOffset = vec(m.value("offset", json()));
    }
    const json joints = j.value("joints", json::object());
    const json shapes = j.value("shapes", json::object());
    for (int i = 0; i < kNumParts; ++i) {
        const std::string &name = s.parts[i].jointName;
        if (!joints.contains(name)) {
            if (error)
                *error = path + " has no " + name;
            return false;
        }
        r.joints[i] = vec(joints[name]);
        if (!shapes.contains(name))
            continue;
        for (const json &js : shapes[name]) {
            ShapeDef sh;
            std::string type = js.value("type", std::string("capsule"));
            sh.type = type == "box" ? ShapeType::Box : type == "sphere" ? ShapeType::Sphere : ShapeType::Capsule;
            sh.a = vec(js.value("a", json()));
            sh.b = vec(js.value("b", json()));
            sh.halfExtent = vec(js.value("halfExtent", json()));
            sh.radius = js.value("radius", 0.0f);
            r.shapes[i].push_back(sh);
        }
    }
    r.mass = j.value("mass", r.mass);
    r.strength = j.value("strength", r.strength);
    rig = std::move(r);
    return true;
}

std::shared_ptr<const CharacterDef> characterDefFor(const std::string &rigPath)
{
    static const std::shared_ptr<const CharacterDef> standard(&standardCharacter(), [](const CharacterDef *) {});
    if (rigPath.empty())
        return standard;

    struct Entry {
        fs::file_time_type time;
        std::shared_ptr<const CharacterDef> def;
    };
    static std::mutex mutex;
    static std::map<std::string, Entry> cache;
    std::lock_guard<std::mutex> lock(mutex);

    std::error_code ec;
    fs::file_time_type time = fs::last_write_time(fs::path(rigPath), ec);
    auto it = cache.find(rigPath);
    if (it != cache.end() && (ec || it->second.time == time))
        return it->second.def;

    Rig rig;
    std::shared_ptr<const CharacterDef> def = standard;
    if (!ec && loadRig(rig, rigPath))
        def = std::make_shared<const CharacterDef>(buildCharacterDef(rig));
    cache[rigPath] = {time, def};
    return def;
}

} // namespace rd
