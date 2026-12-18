#include "render/SceneDraw.h"

#include "character/Rig.h"
#include "character/StandardCharacter.h"
#include "render/CharacterMesh.h"

#include <algorithm>
#include <cmath>

namespace rd {

Vec4 colourFromAbgr(uint32_t c)
{
    return Vec4(float(c & 0xff) / 255.0f, float((c >> 8) & 0xff) / 255.0f, float((c >> 16) & 0xff) / 255.0f,
                float((c >> 24) & 0xff) / 255.0f);
}

namespace {

Vec4 tint(Vec4 c, float amount, Vec4 towards)
{
    Vec4 r = c + (towards - c) * amount;
    return Vec4(r.GetX(), r.GetY(), r.GetZ(), c.GetW());
}

void push(RenderList &out, const Mesh &mesh, const Mat44 &model, Vec4 colour)
{
    if (colour.GetW() < 0.999f)
        out.translucent.push_back({&mesh, model, colour});
    else
        out.opaque.push_back({&mesh, model, colour});
}


MeshData shapeMesh(const ShapeDef &s)
{
    switch (s.type) {
    case ShapeType::Capsule:
        return capsuleMesh(s.a, s.b, s.radius);
    case ShapeType::Sphere:
        return sphereMesh(s.a, s.radius);
    case ShapeType::Box:
        break;
    }
    return boxMesh(s.a, s.halfExtent);
}

} // namespace

bool SceneDraw::init(const std::string &mannequinPath, std::string &error)
{
    const CharacterDef &def = standardCharacter();
    std::array<MeshData, kNumParts> collision;
    for (int i = 0; i < kNumParts; ++i) {
        for (const ShapeDef &s : def.parts[i].shapes) {
            MeshData d = shapeMesh(s);
            collision[i].append(d);
            mCollision[i].emplace_back(d);
        }
    }

    MannequinMeshes mannequin;
    bool loaded = loadMannequin(def, mannequinPath, mannequin, error);
    if (!loaded)
        mannequin.body = collision;
    for (int i = 0; i < kNumParts; ++i) {
        if (!mannequin.body[i].indices.empty())
            mBody[i].upload(mannequin.body[i]);
        if (!mannequin.trim[i].indices.empty())
            mTrim[i].upload(mannequin.trim[i]);
    }
    return loaded;
}

SceneDraw::RigLook &SceneDraw::rigLook(const std::string &path)
{
    std::error_code ec;
    auto time = std::filesystem::last_write_time(std::filesystem::path(path), ec);
    auto &slot = mRigs[path];
    if (slot && (ec || slot->time == time))
        return *slot;
    slot = std::make_unique<RigLook>();
    slot->time = time;
    std::shared_ptr<const CharacterDef> def = characterDefFor(path);
    for (int i = 0; i < kNumParts; ++i)
        for (const ShapeDef &s : def->parts[i].shapes)
            slot->collision[i].emplace_back(shapeMesh(s));
    Rig rig;
    Model placed;
    std::string error;
    if (loadRig(rig, path) && loadPlacedModel(rig, placed, error)) {
        slot->model = bindModel(rig, placed.mesh);
        slot->materials.upload(placed);
        slot->hasModel = !slot->model.indices.empty();
    }
    return *slot;
}

const Mesh &SceneDraw::skinnedMesh(RigLook &look, const std::array<BodyXform, kNumParts> &bodies)
{
    skinModel(look.model, bodies, mSkinScratch);
    if (look.used == look.skinned.size()) {
        MeshData d{mSkinScratch, look.model.indices};
        look.skinned.push_back(std::make_unique<Mesh>(d));
    } else {
        look.skinned[look.used]->updateVertices(mSkinScratch);
    }
    return *look.skinned[look.used++];
}

void SceneDraw::beginFrame()
{
    for (auto &[path, look] : mRigs)
        look->used = 0;
}

const Mesh &SceneDraw::propMesh(const PropInstance &p)
{
    auto key = std::make_tuple(int(p.shape), p.size.GetX(), p.size.GetY(), p.size.GetZ());
    auto it = mProps.find(key);
    if (it != mProps.end())
        return *it->second;
    MeshData d;
    switch (p.shape) {
    case ShapeType::Box:
        d = boxMesh(Vec3::sZero(), p.size);
        break;
    case ShapeType::Sphere:
        d = sphereMesh(Vec3::sZero(), p.size.GetX(), 32, 18);
        break;
    case ShapeType::Capsule:
        d = capsuleMesh(Vec3(0, -p.size.GetY(), 0), Vec3(0, p.size.GetY(), 0), p.size.GetX(), 28, 8);
        break;
    }
    auto &slot = mProps[key];
    slot = std::make_unique<Mesh>(d);
    return *slot;
}

void SceneDraw::addFrame(RenderList &out, const Scene &scene, const FrameState &frame, const SceneDrawOptions &opt)
{
    const Vec4 white(1, 1, 1, 1);
    const Vec4 highlight(1.0f, 0.78f, 0.35f, 1.0f);
    for (size_t c = 0; c < frame.characters.size() && c < scene.characters.size(); ++c) {
        Vec4 base = colourFromAbgr(scene.characters[c].colour | 0xff000000u);
        Vec4 trimBase = colourFromAbgr(scene.characters[c].trimColour | 0xff000000u);
        if (opt.ghostAlpha > 0) {
            base = Vec4(base.GetX(), base.GetY(), base.GetZ(), opt.ghostAlpha);
            trimBase = Vec4(trimBase.GetX(), trimBase.GetY(), trimBase.GetZ(), opt.ghostAlpha);
        }
        bool selected = int(c) == opt.selectedCharacter;
        RigLook *look = scene.characters[c].rig.empty() ? nullptr : &rigLook(scene.characters[c].rig);
        if (look && look->hasModel && !opt.showCollision) {
            bool hovered = opt.hovered.kind == ObjectRef::Kind::Character && opt.hovered.index == int(c);
            Vec4 over = hovered                            ? Vec4(highlight.GetX(), highlight.GetY(), highlight.GetZ(), 0.45f)
                        : selected && opt.ghostAlpha <= 0 ? Vec4(1, 1, 1, 0.12f)
                                                          : Vec4::sZero();
            look->materials.push(out, skinnedMesh(*look, frame.characters[c]), Mat44::sIdentity(), base, over,
                                 base.GetW());
            continue;
        }
        for (int p = 0; p < kNumParts; ++p) {
            const BodyXform &x = frame.characters[c][p];
            Mat44 model = Mat44::sRotationTranslation(x.rot, x.pos);
            bool hovered = opt.hovered.kind == ObjectRef::Kind::Character && opt.hovered.index == int(c) &&
                           (opt.hovered.part < 0 || opt.hovered.part == p);
            auto shade = [&](Vec4 colour) {
                if (hovered)
                    return tint(colour, 0.45f, highlight);
                if (selected && opt.ghostAlpha <= 0)
                    return tint(colour, 0.12f, white);
                return colour;
            };
            if (look) {
                for (const Mesh &m : look->collision[p])
                    push(out, m, model, shade(base));
            } else if (opt.showCollision) {
                for (const Mesh &m : mCollision[p])
                    push(out, m, model, shade(base));
            } else {
                if (mBody[p].valid())
                    push(out, mBody[p], model, shade(base));
                if (mTrim[p].valid())
                    push(out, mTrim[p], model, shade(trimBase));
            }
        }
    }

    for (size_t i = 0; i < frame.props.size() && i < scene.props.size(); ++i) {
        const PropInstance &p = scene.props[i];
        Vec4 colour = colourFromAbgr(p.colour | 0xff000000u);
        bool hovered = opt.hovered.kind == ObjectRef::Kind::Prop && opt.hovered.index == int(i);
        if (hovered)
            colour = tint(colour, 0.45f, highlight);
        if (opt.ghostAlpha > 0)
            colour = Vec4(colour.GetX(), colour.GetY(), colour.GetZ(), opt.ghostAlpha);
        Mat44 model = Mat44::sRotationTranslation(frame.props[i].rot, frame.props[i].pos);
        push(out, propMesh(p), model, colour);
        if (int(i) == opt.selectedProp && opt.ghostAlpha <= 0 && p.shape == ShapeType::Box) {
            Vec3 h = p.size + Vec3::sReplicate(0.01f);
            Vec3 corners[8];
            for (int k = 0; k < 8; ++k)
                corners[k] = model * Vec3(k & 1 ? h.GetX() : -h.GetX(), k & 2 ? h.GetY() : -h.GetY(),
                                          k & 4 ? h.GetZ() : -h.GetZ());
            for (int k = 0; k < 8; ++k)
                for (int bit : {1, 2, 4})
                    if (!(k & bit))
                        out.lines.add(corners[k], corners[k | bit], 0xff40c8ff);
        }
    }

    if (opt.showDebug && opt.ghostAlpha <= 0) {
        for (const DebugShape &d : frame.debug) {
            switch (d.type) {
            case DebugShape::Type::Line:
                out.overlay.add(d.a, d.b, d.colour);
                break;
            case DebugShape::Type::Box:
                out.overlay.box(d.a, d.b, d.colour);
                break;
            case DebugShape::Type::Sphere:
                out.overlay.circle(d.a, Vec3::sAxisY(), d.radius, d.colour, 20);
                out.overlay.circle(d.a, Vec3::sAxisX(), d.radius, d.colour, 20);
                break;
            }
        }
    }
}

void SceneDraw::addForceMarkers(RenderList &out, const Scene &scene, const FrameState &frame, int frameIndex)
{
    for (const EventDef &e : scene.events) {
        if (e.kind != EventKind::Force || !e.enabled)
            continue;
        int age = frameIndex - e.start;
        if (age < -3 || age > 12)
            continue;
        float elev = e.params.get("Elevation", 90.0f) * kDeg;
        float rot = e.params.get("Rotation", -90.0f) * kDeg;
        Vec3 dir(std::sin(elev) * std::cos(rot), std::cos(elev), std::sin(elev) * std::sin(rot));
        float len = 0.15f + 0.03f * e.params.get("Strength", 12.0f);
        uint8_t alpha = uint8_t(255 * std::clamp(1.0f - float(std::max(age, 0)) / 12.0f, 0.2f, 1.0f));
        uint32_t colour = (uint32_t(alpha) << 24) | 0x003c50ffu;
        for (const ObjectRef &r : e.targets) {
            Vec3 at;
            if (r.kind == ObjectRef::Kind::Character && r.index >= 0 && r.index < int(frame.characters.size()))
                at = frame.characters[r.index][std::max(r.part, 0)].pos;
            else if (r.kind == ObjectRef::Kind::Prop && r.index >= 0 && r.index < int(frame.props.size()))
                at = frame.props[r.index].pos;
            else
                continue;
            out.overlay.arrow(at - dir * len, at, colour);
        }
    }
}

} // namespace rd
