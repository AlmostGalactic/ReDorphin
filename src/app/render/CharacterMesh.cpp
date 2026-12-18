#include "render/CharacterMesh.h"

#ifdef _MSC_VER
#pragma warning(push, 0)
#endif
#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#ifdef _MSC_VER
#pragma warning(pop)
#endif

#include <cmath>
#include <cstring>
#include <map>
#include <numeric>
#include <tuple>

namespace rd {

namespace {

// Landmarks of the mannequin model, measured on its left side (+X) in its own T-pose: the
// centres of its joint rings, plus the fingertip, sole and heel.
namespace model {
const Vec3 kShoulder(0.178f, 1.338f, 0.039f), kElbow(0.340f, 1.341f, 0.040f), kWrist(0.585f, 1.344f, 0.066f),
    kFingertip(0.760f, 1.340f, 0.060f);
const Vec3 kHip(0.084f, 0.841f, 0.029f), kKnee(0.128f, 0.455f, 0.016f), kAnkle(0.158f, 0.077f, 0.012f);
const float kSole = -0.004f, kHeel = -0.037f, kToe = 0.161f;
const float kChestLevel = 1.338f, kNeckLevel = 1.474f, kTorsoDepth = 0.05f;
const float kHeight = 1.708f;
} // namespace model

// The part a piece of the model belongs to, from where its centre lies in the model.
Part classify(Vec3 c)
{
    const bool left = c.GetX() >= 0;
    const float x = std::fabs(c.GetX()), y = c.GetY();
    Limb arm = armOf(left ? Side::Left : Side::Right), leg = legOf(left ? Side::Left : Side::Right);
    if (x > 0.17f && y > 1.2f) {
        if (x > 0.58f)
            return arm.end;
        return x > 0.339f ? arm.lower : arm.upper;
    }
    if (y >= 1.53f)
        return Part::Head;
    if (y >= 1.42f)
        return Part::Neck;
    if (y >= 1.2f)
        return Part::UpperSpine;
    if (y >= 1.0f)
        return Part::MiddleSpine;
    if (y >= 0.9f)
        return Part::Pelvis;
    if (y >= 0.5f)
        return leg.upper;
    return y >= 0.1f ? leg.lower : leg.end;
}

// An affine map from model space to the character's rest pose.
struct Placement {
    Vec3 from, to;
    Mat44 linear = Mat44::sIdentity();

    Vec3 point(Vec3 p) const { return to + linear.Multiply3x3(p - from); }
};

// Puts the model bone a->b onto the character bone a2->b2: scaled by `scale` across the bone and
// stretched to the character's length along it.
Placement bone(Vec3 a, Vec3 b, Vec3 a2, Vec3 b2, float scale)
{
    Vec3 d = (b - a).Normalized();
    float k = (b2 - a2).Length() / (b - a).Length();
    Mat44 stretch = Mat44::sIdentity();
    for (int i = 0; i < 3; ++i) {
        Vec3 e = Vec3::sZero();
        e.SetComponent(JPH::uint(i), 1.0f);
        stretch.SetColumn3(i, e * scale + d * ((k - scale) * d[JPH::uint(i)]));
    }
    Quat r = Quat::sFromTo(d, (b2 - a2).Normalized());
    return {a, a2, Mat44::sRotation(r) * stretch};
}

Placement anchored(Vec3 from, Vec3 to, Vec3 scale) { return {from, to, Mat44::sScale(scale)}; }

Vec3 mirrorX(Vec3 v) { return Vec3(-v.GetX(), v.GetY(), v.GetZ()); }

Placement placementFor(const CharacterDef &def, Part p, float s)
{
    auto pivot = [&](Part q) { return def.part(q).pivot; };
    const Vec3 uniform = Vec3::sReplicate(s);
    switch (p) {
    case Part::Head:
    case Part::Neck:
        return anchored(Vec3(0, model::kNeckLevel, model::kTorsoDepth),
                        (pivot(Part::Neck) + pivot(Part::Head)) * 0.5f, uniform);
    case Part::UpperSpine:
    case Part::MiddleSpine:
    case Part::LowerSpine:
        return anchored(Vec3(0, model::kChestLevel, model::kTorsoDepth),
                        Vec3(0, pivot(Part::LeftUpperArm).GetY(), pivot(Part::UpperSpine).GetZ()), uniform);
    case Part::Pelvis:
        return anchored(Vec3(0, model::kHip.GetY(), model::kTorsoDepth),
                        Vec3(0, pivot(Part::LeftUpperLeg).GetY(), pivot(Part::Pelvis).GetZ()), uniform);
    default:
        break;
    }

    const bool left = sideOf(p) == Side::Left;
    auto m = [&](Vec3 v) { return left ? v : mirrorX(v); };
    Limb arm = armOf(sideOf(p)), leg = legOf(sideOf(p));
    if (p == arm.upper)
        return bone(m(model::kShoulder), m(model::kElbow), pivot(arm.upper), pivot(arm.lower), s);
    if (p == arm.lower)
        return bone(m(model::kElbow), m(model::kWrist), pivot(arm.lower), pivot(arm.end), s);
    if (p == arm.end) {
        const ShapeDef &hand = def.part(p).shapes.front();
        Vec3 tip = pivot(p) + hand.a - Vec3(0, hand.halfExtent.GetY(), 0);
        return bone(m(model::kWrist), m(model::kFingertip), pivot(p), tip, s);
    }
    if (p == leg.upper)
        return bone(m(model::kHip), m(model::kKnee), pivot(leg.upper), pivot(leg.lower), s);
    if (p == leg.lower)
        return bone(m(model::kKnee), m(model::kAnkle), pivot(leg.lower), pivot(leg.end), s);

    // Feet are fitted to the collision box: sole on its underside, heel to toe along its length.
    const ShapeDef &foot = def.part(p).shapes.front();
    Vec3 ankle = pivot(p);
    float sole = ankle.GetY() + foot.a.GetY() - foot.halfExtent.GetY();
    float heel = ankle.GetZ() + foot.a.GetZ() - foot.halfExtent.GetZ();
    Vec3 from = m(Vec3(model::kAnkle.GetX(), model::kSole, model::kHeel));
    Vec3 scale(s, (ankle.GetY() - sole) / (model::kAnkle.GetY() - model::kSole),
               2.0f * foot.halfExtent.GetZ() / (model::kToe - model::kHeel));
    return anchored(from, Vec3(ankle.GetX(), sole, heel), scale);
}

struct Piece {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    bool trim = false;
};

// Splits a triangle soup into its connected pieces, treating vertices at the same position as
// one even when their normals or texture coordinates differ.
std::vector<Piece> connectedPieces(const Piece &soup)
{
    std::map<std::tuple<int, int, int>, uint32_t> weld;
    std::vector<uint32_t> id(soup.vertices.size());
    for (size_t i = 0; i < soup.vertices.size(); ++i) {
        const float *p = soup.vertices[i].pos;
        auto key = std::make_tuple(int(std::lround(p[0] * 1e5f)), int(std::lround(p[1] * 1e5f)),
                                   int(std::lround(p[2] * 1e5f)));
        id[i] = weld.emplace(key, uint32_t(weld.size())).first->second;
    }
    std::vector<uint32_t> parent(weld.size());
    std::iota(parent.begin(), parent.end(), 0u);
    auto find = [&](uint32_t x) {
        while (parent[x] != x)
            x = parent[x] = parent[parent[x]];
        return x;
    };
    for (size_t t = 0; t < soup.indices.size(); t += 3) {
        uint32_t a = find(id[soup.indices[t]]);
        parent[find(id[soup.indices[t + 1]])] = a;
        parent[find(id[soup.indices[t + 2]])] = a;
    }

    std::map<uint32_t, size_t> pieceOf;
    std::vector<Piece> pieces;
    std::vector<uint32_t> remap(soup.vertices.size(), UINT32_MAX);
    for (size_t t = 0; t < soup.indices.size(); ++t) {
        uint32_t v = soup.indices[t];
        auto [it, added] = pieceOf.emplace(find(id[v]), pieces.size());
        if (added)
            pieces.push_back({{}, {}, soup.trim});
        Piece &piece = pieces[it->second];
        if (remap[v] == UINT32_MAX) {
            remap[v] = uint32_t(piece.vertices.size());
            piece.vertices.push_back(soup.vertices[v]);
        }
        piece.indices.push_back(remap[v]);
    }
    return pieces;
}

void smoothNormals(std::vector<Vertex> &verts, const std::vector<uint32_t> &indices)
{
    std::vector<Vec3> n(verts.size(), Vec3::sZero());
    auto pos = [&](uint32_t i) { return Vec3(verts[i].pos[0], verts[i].pos[1], verts[i].pos[2]); };
    for (size_t t = 0; t + 2 < indices.size(); t += 3) {
        uint32_t a = indices[t], b = indices[t + 1], c = indices[t + 2];
        Vec3 f = (pos(b) - pos(a)).Cross(pos(c) - pos(a));
        n[a] += f;
        n[b] += f;
        n[c] += f;
    }
    for (size_t i = 0; i < verts.size(); ++i) {
        Vec3 d = n[i].NormalizedOr(Vec3::sAxisY());
        verts[i].normal[0] = d.GetX();
        verts[i].normal[1] = d.GetY();
        verts[i].normal[2] = d.GetZ();
    }
}

bool readModel(const std::string &path, std::vector<Piece> &soups, std::string &error)
{
    cgltf_options options{};
    cgltf_data *data = nullptr;
    if (cgltf_parse_file(&options, path.c_str(), &data) != cgltf_result_success) {
        error = "cannot read " + path;
        return false;
    }
    if (cgltf_load_buffers(&options, data, path.c_str()) != cgltf_result_success) {
        cgltf_free(data);
        error = "cannot load the buffers of " + path;
        return false;
    }
    for (cgltf_size n = 0; n < data->nodes_count; ++n) {
        const cgltf_node &node = data->nodes[n];
        if (!node.mesh)
            continue;
        float m[16];
        cgltf_node_transform_world(&node, m);
        Mat44 world(Vec4(m[0], m[1], m[2], m[3]), Vec4(m[4], m[5], m[6], m[7]), Vec4(m[8], m[9], m[10], m[11]),
                    Vec4(m[12], m[13], m[14], m[15]));
        Mat44 normalMatrix = world.Inversed3x3().Transposed3x3();
        for (cgltf_size pi = 0; pi < node.mesh->primitives_count; ++pi) {
            const cgltf_primitive &prim = node.mesh->primitives[pi];
            const cgltf_accessor *positions = nullptr, *normals = nullptr;
            for (cgltf_size a = 0; a < prim.attributes_count; ++a) {
                if (prim.attributes[a].type == cgltf_attribute_type_position)
                    positions = prim.attributes[a].data;
                else if (prim.attributes[a].type == cgltf_attribute_type_normal)
                    normals = prim.attributes[a].data;
            }
            if (prim.type != cgltf_primitive_type_triangles || !positions)
                continue;
            Piece soup;
            soup.trim = prim.material && prim.material->name && std::strstr(prim.material->name, "joint");
            for (cgltf_size v = 0; v < positions->count; ++v) {
                float p[3], nrm[3] = {0, 0, 0};
                cgltf_accessor_read_float(positions, v, p, 3);
                if (normals)
                    cgltf_accessor_read_float(normals, v, nrm, 3);
                Vec3 wp = world * Vec3(p[0], p[1], p[2]);
                Vec3 wn = normalMatrix.Multiply3x3(Vec3(nrm[0], nrm[1], nrm[2])).NormalizedOr(Vec3::sAxisY());
                soup.vertices.push_back({{wp.GetX(), wp.GetY(), wp.GetZ()}, {wn.GetX(), wn.GetY(), wn.GetZ()}});
            }
            if (prim.indices) {
                for (cgltf_size i = 0; i < prim.indices->count; ++i)
                    soup.indices.push_back(uint32_t(cgltf_accessor_read_index(prim.indices, i)));
            } else {
                for (cgltf_size i = 0; i < positions->count; ++i)
                    soup.indices.push_back(uint32_t(i));
            }
            if (!normals)
                smoothNormals(soup.vertices, soup.indices);
            soups.push_back(std::move(soup));
        }
    }
    cgltf_free(data);
    if (soups.empty()) {
        error = path + " has no triangle meshes";
        return false;
    }
    return true;
}

} // namespace

bool loadMannequin(const CharacterDef &def, const std::string &path, MannequinMeshes &out, std::string &error)
{
    std::vector<Piece> soups;
    if (!readModel(path, soups, error))
        return false;

    const ShapeDef &skull = def.part(Part::Head).shapes.front();
    const float headTop = def.part(Part::Head).pivot.GetY() + skull.a.GetY() + skull.radius;
    const float scale = headTop / model::kHeight;

    std::array<Placement, kNumParts> placements;
    for (int i = 0; i < kNumParts; ++i)
        placements[i] = placementFor(def, Part(i), scale);

    out = {};
    for (const Piece &soup : soups) {
        for (Piece &piece : connectedPieces(soup)) {
            Vec3 centre = Vec3::sZero();
            for (const Vertex &v : piece.vertices)
                centre += Vec3(v.pos[0], v.pos[1], v.pos[2]);
            centre /= float(piece.vertices.size());
            Part part = classify(centre);
            const Placement &place = placements[idx(part)];
            Mat44 normalMatrix = place.linear.Inversed3x3().Transposed3x3();
            Vec3 pivot = def.part(part).pivot;
            for (Vertex &v : piece.vertices) {
                Vec3 p = place.point(Vec3(v.pos[0], v.pos[1], v.pos[2])) - pivot;
                Vec3 n = normalMatrix.Multiply3x3(Vec3(v.normal[0], v.normal[1], v.normal[2])).NormalizedOr(Vec3::sAxisY());
                v = {{p.GetX(), p.GetY(), p.GetZ()}, {n.GetX(), n.GetY(), n.GetZ()}};
            }
            MeshData mesh{std::move(piece.vertices), std::move(piece.indices)};
            (piece.trim ? out.trim : out.body)[idx(part)].append(mesh);
        }
    }
    return true;
}

bool readModelMesh(const std::string &path, MeshData &out, std::string &error)
{
    std::vector<Piece> soups;
    if (!readModel(path, soups, error))
        return false;
    out = {};
    for (Piece &soup : soups)
        out.append({std::move(soup.vertices), std::move(soup.indices)});
    return true;
}

} // namespace rd
