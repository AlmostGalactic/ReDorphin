#include "io/SceneIO.h"

#include <nlohmann/json.hpp>

#include <cstdio>
#include <fstream>
#include <sstream>

namespace rd {

using json = nlohmann::json;

namespace {

constexpr int kFormatVersion = 1;

json vec(Vec3 v)
{
    return json::array({v.GetX(), v.GetY(), v.GetZ()});
}

Vec3 vec(const json &j, Vec3 fallback = Vec3::sZero())
{
    if (!j.is_array() || j.size() != 3)
        return fallback;
    return Vec3(j[0].get<float>(), j[1].get<float>(), j[2].get<float>());
}

json quat(Quat q)
{
    return json::array({q.GetX(), q.GetY(), q.GetZ(), q.GetW()});
}

Quat quat(const json &j)
{
    if (!j.is_array() || j.size() != 4)
        return Quat::sIdentity();
    return Quat(j[0].get<float>(), j[1].get<float>(), j[2].get<float>(), j[3].get<float>()).Normalized();
}

std::string hex(uint32_t c)
{
    char buf[16];
    std::snprintf(buf, sizeof buf, "#%08x", c);
    return buf;
}

uint32_t unhex(const json &j, uint32_t fallback)
{
    if (!j.is_string())
        return fallback;
    std::string s = j.get<std::string>();
    if (!s.empty() && s[0] == '#')
        s = s.substr(1);
    try {
        return uint32_t(std::stoul(s, nullptr, 16));
    } catch (...) {
        return fallback;
    }
}

json ref(const ObjectRef &r)
{
    json j;
    if (r.kind == ObjectRef::Kind::Prop) {
        j["prop"] = r.index;
    } else {
        j["character"] = r.index;
        if (r.part >= 0)
            j["part"] = partName(Part(r.part));
    }
    return j;
}

ObjectRef ref(const json &j)
{
    ObjectRef r;
    if (j.contains("prop")) {
        r.kind = ObjectRef::Kind::Prop;
        r.index = j["prop"].get<int>();
    } else {
        r.index = j.value("character", -1);
        Part p = Part::Pelvis;
        if (j.contains("part") && partFromName(j["part"].get<std::string>(), p))
            r.part = idx(p);
    }
    return r;
}

json refs(const ObjectList &l)
{
    json a = json::array();
    for (const ObjectRef &r : l)
        a.push_back(ref(r));
    return a;
}

ObjectList refs(const json &j)
{
    ObjectList l;
    if (j.is_array())
        for (const json &e : j)
            l.push_back(ref(e));
    return l;
}

json pose(const Pose &p)
{
    json j = json::object();
    for (int i = 0; i < kNumParts; ++i) {
        Quat q = p.local[i];
        if (!q.IsClose(Quat::sIdentity(), 1e-10f))
            j[partName(Part(i))] = quat(q);
    }
    return j;
}

Pose pose(const json &j)
{
    Pose p;
    for (int i = 0; i < kNumParts; ++i) {
        auto it = j.find(partName(Part(i)));
        if (it != j.end())
            p.local[i] = quat(*it);
    }
    return p;
}

const char *shapeName(ShapeType s)
{
    switch (s) {
    case ShapeType::Box:
        return "box";
    case ShapeType::Sphere:
        return "sphere";
    case ShapeType::Capsule:
        return "capsule";
    }
    return "box";
}

ShapeType shapeFromName(const std::string &s)
{
    if (s == "sphere")
        return ShapeType::Sphere;
    if (s == "capsule")
        return ShapeType::Capsule;
    return ShapeType::Box;
}

Material material(const json &j, Material fallback)
{
    Material m = fallback;
    if (j.is_string())
        materialFromName(j.get<std::string>(), m);
    return m;
}

json toJson(const Scene &s)
{
    json j;
    j["format"] = "redorphin-scene";
    j["version"] = kFormatVersion;
    j["frames"] = s.frames;
    j["notes"] = s.notes;

    const SceneSettings &st = s.settings;
    j["settings"] = {{"frameRate", st.frameRate},
                     {"simulationRate", st.simulationRate},
                     {"solverIterations", st.solverIterations},
                     {"gravity", vec(st.gravity)},
                     {"groundPlane", st.groundPlane},
                     {"groundMaterial", materialName(st.groundMaterial)},
                     {"strengthScale", st.strengthScale}};

    json chars = json::array();
    for (const CharacterInstance &c : s.characters) {
        json cj = {{"name", c.name},
                   {"position", vec(c.position)},
                   {"yaw", c.yaw / kDeg},
                   {"pose", pose(c.pose)},
                   {"velocity", vec(c.velocity)},
                   {"material", materialName(c.material)},
                   {"muscleTone", c.muscleTone},
                   {"muscleDamping", c.muscleDamping},
                   {"startle", c.startle},
                   {"colour", hex(c.colour)},
                   {"trimColour", hex(c.trimColour)}};
        if (!c.rig.empty())
            cj["rig"] = c.rig;
        chars.push_back(cj);
    }
    j["characters"] = chars;

    json props = json::array();
    for (const PropInstance &p : s.props) {
        props.push_back({{"name", p.name},
                         {"shape", shapeName(p.shape)},
                         {"size", vec(p.size)},
                         {"position", vec(p.position)},
                         {"rotation", quat(p.rotation)},
                         {"dynamic", p.dynamic},
                         {"mass", p.mass},
                   {"velocity", vec(p.velocity)},
                   {"material", materialName(p.material)},
                   {"colour", hex(p.colour)}});
    }
    j["props"] = props;

    json events = json::array();
    for (const EventDef &e : s.events) {
        json ej = {{"kind", eventKindName(e.kind)},
                   {"name", e.name},
                   {"enabled", e.enabled},
                   {"character", e.character},
                   {"track", e.track},
                   {"start", e.start},
                   {"end", e.end},
                   {"targets", refs(e.targets)}};
        if (e.kind == EventKind::Behaviour)
            ej["behaviour"] = e.behaviour;
        json params = json::object();
        for (const auto &[k, v] : e.params.numbers)
            params[k] = v;
        ej["params"] = params;
        json objects = json::object();
        for (const auto &[k, v] : e.params.objects)
            objects[k] = refs(v);
        ej["objects"] = objects;
        if (e.pose)
            ej["pose"] = pose(*e.pose);
        if (!e.clip.empty())
            ej["clip"] = e.clip;
        events.push_back(ej);
    }
    j["events"] = events;
    return j;
}

Scene fromJson(const json &j)
{
    Scene s;
    s.frames = j.value("frames", 300);
    s.notes = j.value("notes", std::string());
    if (j.contains("settings")) {
        const json &st = j["settings"];
        s.settings.frameRate = st.value("frameRate", 60);
        s.settings.simulationRate = st.value("simulationRate", 120);
        s.settings.solverIterations = st.value("solverIterations", 24);
        s.settings.gravity = vec(st.value("gravity", json()), s.settings.gravity);
        s.settings.groundPlane = st.value("groundPlane", true);
        s.settings.groundMaterial = material(st.value("groundMaterial", json()), Material::Default);
        s.settings.strengthScale = st.value("strengthScale", 1.0f);
    }
    for (const json &cj : j.value("characters", json::array())) {
        CharacterInstance c;
        c.name = cj.value("name", c.name);
        c.rig = cj.value("rig", std::string());
        c.position = vec(cj.value("position", json()));
        c.yaw = cj.value("yaw", 0.0f) * kDeg;
        if (cj.contains("pose"))
            c.pose = pose(cj["pose"]);
        c.velocity = vec(cj.value("velocity", json()));
        c.material = material(cj.value("material", json()), Material::Skin);
        c.muscleTone = cj.value("muscleTone", c.muscleTone);
        c.muscleDamping = cj.value("muscleDamping", c.muscleDamping);
        c.startle = cj.value("startle", c.startle);
        c.colour = unhex(cj.value("colour", json()), c.colour);
        c.trimColour = unhex(cj.value("trimColour", json()), c.trimColour);
        s.characters.push_back(c);
    }
    for (const json &pj : j.value("props", json::array())) {
        PropInstance p;
        p.name = pj.value("name", p.name);
        p.shape = shapeFromName(pj.value("shape", std::string("box")));
        p.size = vec(pj.value("size", json()), p.size);
        p.position = vec(pj.value("position", json()), p.position);
        p.rotation = quat(pj.value("rotation", json()));
        p.dynamic = pj.value("dynamic", false);
        p.mass = pj.value("mass", p.mass);
        p.velocity = vec(pj.value("velocity", json()));
        p.material = material(pj.value("material", json()), Material::Default);
        p.colour = unhex(pj.value("colour", json()), p.colour);
        s.props.push_back(p);
    }
    for (const json &ej : j.value("events", json::array())) {
        EventKind kind;
        if (!eventKindFromName(ej.value("kind", std::string()), kind))
            continue;
        EventDef e = makeEvent(kind, ej.value("character", 0), ej.value("start", 1), ej.value("behaviour", std::string()));
        e.name = ej.value("name", e.name);
        e.enabled = ej.value("enabled", true);
        e.track = ej.value("track", 0);
        e.end = ej.value("end", e.end);
        e.targets = refs(ej.value("targets", json::array()));
        const json params = ej.value("params", json::object());
        for (const auto &[k, v] : params.items())
            if (v.is_number())
                e.params.numbers[k] = v.get<float>();
        const json objects = ej.value("objects", json::object());
        for (const auto &[k, v] : objects.items())
            e.params.objects[k] = refs(v);
        if (ej.contains("pose"))
            e.pose = pose(ej["pose"]);
        e.clip = ej.value("clip", std::string());
        s.events.push_back(e);
    }
    return s;
}

} // namespace

std::string sceneToString(const Scene &scene)
{
    return toJson(scene).dump(2);
}

bool sceneFromString(Scene &scene, const std::string &text, std::string *error)
{
    try {
        json j = json::parse(text);
        if (j.value("format", std::string()) != "redorphin-scene") {
            if (error)
                *error = "not a ReDorphin scene";
            return false;
        }
        scene = fromJson(j);
        return true;
    } catch (const std::exception &e) {
        if (error)
            *error = e.what();
        return false;
    }
}

bool saveScene(const Scene &scene, const std::string &path, std::string *error)
{
    std::ofstream f(path, std::ios::binary);
    if (!f) {
        if (error)
            *error = "cannot write " + path;
        return false;
    }
    f << sceneToString(scene);
    return bool(f);
}

bool loadScene(Scene &scene, const std::string &path, std::string *error)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        if (error)
            *error = "cannot read " + path;
        return false;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    return sceneFromString(scene, ss.str(), error);
}

} // namespace rd
