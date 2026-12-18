#include "render/RigModel.h"

#include "character/StandardCharacter.h"
#include "render/CharacterMesh.h"

#include <algorithm>
#include <cmath>

namespace rd {

namespace {

Vec3 posOf(const Vertex &v) { return Vec3(v.pos[0], v.pos[1], v.pos[2]); }
Vec3 normalOf(const Vertex &v) { return Vec3(v.normal[0], v.normal[1], v.normal[2]); }

Quat modelTurn(const Rig &rig)
{
    Quat turn = Quat::sRotation(Vec3::sAxisY(), rig.modelYaw);
    if (rig.modelZUp)
        turn = turn * Quat::sRotation(Vec3::sAxisX(), -0.5f * 3.14159265f);
    return turn;
}

// The middle of a part's shape as a segment with a thickness, in model space.
struct Core {
    Vec3 a, b;
    float radius;
};

std::array<Core, kNumParts> cores(const Rig &rig)
{
    RigFrames f = rigFrames(rig);
    auto shapes = defaultShapes(rig);
    std::array<Core, kNumParts> out;
    for (int i = 0; i < kNumParts; ++i) {
        const ShapeDef &s = shapes[i].front();
        Core c{};
        switch (s.type) {
        case ShapeType::Capsule:
            c = {s.a, s.b, s.radius};
            break;
        case ShapeType::Sphere:
            c = {s.a, s.a, s.radius};
            break;
        case ShapeType::Box: {
            Vec3 h = s.halfExtent;
            int longest = h.GetX() > h.GetY() ? (h.GetX() > h.GetZ() ? 0 : 2) : (h.GetY() > h.GetZ() ? 1 : 2);
            float rest[2];
            for (int k = 0, n = 0; k < 3; ++k)
                if (k != longest)
                    rest[n++] = h[k];
            float r = std::max(rest[0], rest[1]);
            Vec3 axis = Vec3::sZero();
            axis.SetComponent(JPH::uint(longest), std::max(h[longest] - r, 0.0f));
            c = {s.a - axis, s.a + axis, r};
            break;
        }
        }
        Quat back = f.rotation[i].Conjugated();
        out[i] = {back * c.a + rig.joints[i], back * c.b + rig.joints[i], std::max(c.radius, 0.01f)};
    }
    return out;
}

float segmentDistance(Vec3 p, Vec3 a, Vec3 b)
{
    Vec3 ab = b - a;
    float len2 = ab.LengthSq();
    float t = len2 > 1e-12f ? std::clamp((p - a).Dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
    return (p - (a + ab * t)).Length();
}

bool adjacent(int a, int b)
{
    const CharacterDef &s = standardCharacter();
    return s.parts[a].parent == b || s.parts[b].parent == a;
}

float percentile(std::vector<float> v, float q)
{
    if (v.empty())
        return 0.0f;
    size_t k = std::min(v.size() - 1, size_t(q * float(v.size() - 1) + 0.5f));
    std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(k), v.end());
    return v[k];
}

} // namespace

MeshData placeModel(const MeshData &raw, const Rig &rig)
{
    MeshData out = raw;
    Quat turn = modelTurn(rig);
    for (Vertex &v : out.vertices) {
        Vec3 p = turn * (posOf(v) * rig.modelScale) + rig.modelOffset;
        Vec3 n = turn * normalOf(v);
        p.StoreFloat3(reinterpret_cast<JPH::Float3 *>(v.pos));
        n.StoreFloat3(reinterpret_cast<JPH::Float3 *>(v.normal));
    }
    return out;
}

bool loadPlacedModel(const Rig &rig, Model &out, std::string &error)
{
    if (rig.model.empty()) {
        error = "the rig has no model";
        return false;
    }
    if (!readModelFile(rig.model, out, error))
        return false;
    out.mesh = placeModel(out.mesh, rig);
    return true;
}

std::vector<int> assignParts(const Rig &rig, const MeshData &placed)
{
    auto c = cores(rig);
    std::vector<int> out(placed.vertices.size(), 0);
    for (size_t v = 0; v < placed.vertices.size(); ++v) {
        Vec3 p = posOf(placed.vertices[v]);
        float best = 1e30f;
        for (int i = 0; i < kNumParts; ++i) {
            float s = segmentDistance(p, c[i].a, c[i].b) / c[i].radius;
            if (s < best) {
                best = s;
                out[v] = i;
            }
        }
    }
    return out;
}

SkinnedModel bindModel(const Rig &rig, const MeshData &placed)
{
    auto c = cores(rig);
    RigFrames f = rigFrames(rig);
    std::vector<int> owner = assignParts(rig, placed);
    SkinnedModel m;
    m.indices = placed.indices;
    m.vertices.resize(placed.vertices.size());
    for (size_t v = 0; v < placed.vertices.size(); ++v) {
        Vec3 p = posOf(placed.vertices[v]), n = normalOf(placed.vertices[v]);
        int first = owner[v];
        float s1 = segmentDistance(p, c[first].a, c[first].b) / c[first].radius;
        int second = first;
        float s2 = 1e30f;
        for (int i = 0; i < kNumParts; ++i) {
            if (!adjacent(i, first))
                continue;
            float s = segmentDistance(p, c[i].a, c[i].b) / c[i].radius;
            if (s < s2) {
                s2 = s;
                second = i;
            }
        }
        // Even shares where two parts are as close, none once one is clearly closer.
        float x = std::clamp(1.0f - (s2 - s1) / 0.5f, 0.0f, 1.0f);
        float w2 = 0.5f * x * x * (3.0f - 2.0f * x);
        SkinnedModel::Influence &in = m.vertices[v];
        in.uv[0] = placed.vertices[v].uv[0];
        in.uv[1] = placed.vertices[v].uv[1];
        int parts[2] = {first, second};
        float weights[2] = {1.0f - w2, w2};
        for (int k = 0; k < 2; ++k) {
            in.part[k] = parts[k];
            in.weight[k] = weights[k];
            in.pos[k] = f.rotation[parts[k]] * (p - rig.joints[parts[k]]);
            in.normal[k] = f.rotation[parts[k]] * n;
        }
    }
    return m;
}

void skinModel(const SkinnedModel &model, const std::array<BodyXform, kNumParts> &bodies, std::vector<Vertex> &out)
{
    out.resize(model.vertices.size());
    for (size_t v = 0; v < model.vertices.size(); ++v) {
        const SkinnedModel::Influence &in = model.vertices[v];
        Vec3 p = Vec3::sZero(), n = Vec3::sZero();
        for (int k = 0; k < 2; ++k) {
            if (in.weight[k] <= 0.0f)
                continue;
            const BodyXform &x = bodies[in.part[k]];
            p += (x.rot * in.pos[k] + x.pos) * in.weight[k];
            n += (x.rot * in.normal[k]) * in.weight[k];
        }
        n = n.NormalizedOr(Vec3::sAxisY());
        out[v] = {{p.GetX(), p.GetY(), p.GetZ()}, {n.GetX(), n.GetY(), n.GetZ()}, {in.uv[0], in.uv[1]}};
    }
}

void ModelLook::upload(const Model &model)
{
    mGroups = model.groups;
    mMaterials.clear();
    mMaterials.resize(model.materials.size());
    for (size_t i = 0; i < model.materials.size(); ++i) {
        const ModelMaterial &src = model.materials[i];
        Material &m = mMaterials[i];
        m.colour = src.colour;
        m.cutoff = src.cutoff;
        bool white = src.colour.GetX() > 0.99f && src.colour.GetY() > 0.99f && src.colour.GetZ() > 0.99f;
        m.own = !src.rgba.empty() || !white;
        if (!src.rgba.empty()) {
            m.texture = std::make_unique<Texture>();
            m.texture->upload(src.width, src.height, src.rgba.data());
        }
    }
}

void ModelLook::push(RenderList &out, const Mesh &mesh, const Mat44 &at, Vec4 plain, Vec4 highlight, float alpha) const
{
    auto blend = [&](Vec4 c) {
        Vec4 r = c + (highlight - c) * highlight.GetW();
        return Vec4(r.GetX(), r.GetY(), r.GetZ(), alpha);
    };
    for (const ModelGroup &g : mGroups) {
        DrawItem d;
        d.mesh = &mesh;
        d.model = at;
        d.first = g.first;
        d.count = g.count;
        const Material *m = g.material >= 0 && g.material < int(mMaterials.size()) ? &mMaterials[g.material] : nullptr;
        if (m && m->own) {
            d.colour = blend(m->colour);
            d.texture = m->texture ? m->texture->id() : 0;
            d.cutoff = m->cutoff;
        } else {
            d.colour = blend(plain);
        }
        (alpha < 0.999f ? out.translucent : out.opaque).push_back(d);
    }
}

std::array<std::vector<ShapeDef>, kNumParts> fitShapes(const Rig &rig, const MeshData &placed)
{
    auto shapes = defaultShapes(rig);
    RigFrames f = rigFrames(rig);
    std::vector<int> owner = assignParts(rig, placed);
    std::array<std::vector<Vec3>, kNumParts> points;
    for (size_t v = 0; v < placed.vertices.size(); ++v) {
        int p = owner[v];
        points[p].push_back(f.rotation[p] * (posOf(placed.vertices[v]) - rig.joints[p]));
    }

    for (int i = 0; i < kNumParts; ++i) {
        const std::vector<Vec3> &pts = points[i];
        if (pts.size() < 8)
            continue;
        ShapeDef &s = shapes[i].front();
        const float r0 = s.type == ShapeType::Box ? 0.0f : s.radius;
        auto axisRange = [&](int axis, float lo, float hi) {
            std::vector<float> v;
            v.reserve(pts.size());
            for (Vec3 p : pts)
                v.push_back(p[axis]);
            return std::make_pair(percentile(v, lo), percentile(v, hi));
        };
        auto limit = [&](float r) { return std::clamp(r, 0.4f * r0, 2.5f * r0); };

        Part part = Part(i);
        bool torso = part == Part::Pelvis || part == Part::LowerSpine || part == Part::MiddleSpine ||
                     part == Part::UpperSpine;
        if (s.type == ShapeType::Capsule && torso) {
            // Across the body: as deep as the slice of torso, as wide as it less the round ends.
            auto [x0, x1] = axisRange(0, 0.05f, 0.95f);
            auto [y0, y1] = axisRange(1, 0.05f, 0.95f);
            auto [z0, z1] = axisRange(2, 0.05f, 0.95f);
            // Arms held near the body would widen it; keep the torso within reach of the standard
            // proportions.
            float r = std::clamp(0.9f * 0.5f * (z1 - z0), 0.6f * r0, 1.5f * r0);
            float wide = 0.5f * (s.b - s.a).Length() + r0;
            float half = std::clamp(0.45f * (x1 - x0), 0.7f * wide, 1.3f * wide) - r;
            half = std::max(half, 0.005f);
            Vec3 c(0.0f, 0.5f * (y0 + y1), 0.5f * (z0 + z1));
            s.a = c - Vec3(half, 0, 0);
            s.b = c + Vec3(half, 0, 0);
            s.radius = r;
        } else if (s.type == ShapeType::Capsule) {
            // Along the bone: centred in the limb, as thick as it.
            Vec3 u = (s.b - s.a).NormalizedOr(Vec3::sAxisY());
            Vec3 mean = Vec3::sZero();
            for (Vec3 p : pts) {
                Vec3 d = p - s.a;
                mean += d - u * d.Dot(u);
            }
            mean /= float(pts.size());
            std::vector<float> dist;
            dist.reserve(pts.size());
            for (Vec3 p : pts) {
                Vec3 d = p - s.a;
                dist.push_back((d - u * d.Dot(u) - mean).Length());
            }
            float r = limit(0.9f * percentile(dist, 0.8f));
            if (mean.Length() > r)
                mean = mean.Normalized() * r;
            s.a += mean;
            s.b += mean;
            s.radius = r;
        } else if (s.type == ShapeType::Sphere) {
            Vec3 lo, hi;
            for (int k = 0; k < 3; ++k) {
                auto [a, b] = axisRange(k, 0.02f, 0.98f);
                lo.SetComponent(JPH::uint(k), a);
                hi.SetComponent(JPH::uint(k), b);
            }
            Vec3 h = (hi - lo) * 0.5f;
            s.a = (lo + hi) * 0.5f;
            s.radius = limit(0.9f * (h.GetX() + h.GetY() + h.GetZ()) / 3.0f);
        } else {
            // Hands and feet: the box around them; feet down to the lowest point of the sole.
            bool foot = part == Part::LeftFoot || part == Part::RightFoot;
            Vec3 lo, hi;
            for (int k = 0; k < 3; ++k) {
                bool sole = foot && k == 1;
                auto [a, b] = axisRange(k, sole ? 0.0f : 0.02f, 0.98f);
                lo.SetComponent(JPH::uint(k), a);
                hi.SetComponent(JPH::uint(k), b);
            }
            Vec3 h = Vec3::sMax((hi - lo) * 0.5f, Vec3::sReplicate(0.008f));
            Vec3 shrink = foot ? Vec3(0.95f, 1.0f, 1.0f) : Vec3(0.9f, 0.95f, 0.9f);
            Vec3 c = (lo + hi) * 0.5f;
            if (foot)
                c.SetY(lo.GetY() + h.GetY());
            s.a = c;
            s.halfExtent = h * shrink;
        }
    }
    return shapes;
}

} // namespace rd
