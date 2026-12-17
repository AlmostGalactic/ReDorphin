#include "render/CharacterMesh.h"

#include <cmath>

namespace rd {

namespace {

// A cross-section of a lofted shape: an ellipse (or superellipse) around `centre` spanned by
// the directions u and v.
struct Ring {
    Vec3 centre;
    float ru, rv;
};

float spow(float x, float e) { return std::copysign(std::pow(std::fabs(x), e), x); }

// Joins consecutive rings into a closed tube with capped ends and smooth normals.
MeshData loft(const std::vector<Ring> &rings, Vec3 u, Vec3 v, float roundness = 2.0f, int segments = 28)
{
    MeshData m;
    const float e = 2.0f / roundness;
    for (const Ring &r : rings) {
        for (int j = 0; j < segments; ++j) {
            float t = 2.0f * kPi * float(j) / float(segments);
            Vec3 p = r.centre + u * (r.ru * spow(std::cos(t), e)) + v * (r.rv * spow(std::sin(t), e));
            m.vertices.push_back({{p.GetX(), p.GetY(), p.GetZ()}, {0, 0, 0}});
        }
    }
    uint32_t n = uint32_t(segments);
    for (uint32_t r = 0; r + 1 < rings.size(); ++r) {
        for (uint32_t j = 0; j < n; ++j) {
            uint32_t a = r * n + j, b = r * n + (j + 1) % n, c = a + n, d = b + n;
            m.indices.insert(m.indices.end(), {a, b, c, b, d, c});
        }
    }
    for (int end = 0; end < 2; ++end) {
        const Ring &r = end ? rings.back() : rings.front();
        uint32_t base = end ? uint32_t(rings.size() - 1) * n : 0;
        uint32_t centre = uint32_t(m.vertices.size());
        m.vertices.push_back({{r.centre.GetX(), r.centre.GetY(), r.centre.GetZ()}, {0, 0, 0}});
        for (uint32_t j = 0; j < n; ++j) {
            uint32_t a = base + j, b = base + (j + 1) % n;
            if (end)
                m.indices.insert(m.indices.end(), {centre, a, b});
            else
                m.indices.insert(m.indices.end(), {centre, b, a});
        }
    }

    // Smooth normals from the faces around each vertex. Orientation is fixed afterwards so
    // callers need not care which way the rings wind.
    std::vector<Vec3> normals(m.vertices.size(), Vec3::sZero());
    auto pos = [&](uint32_t i) { return Vec3(m.vertices[i].pos[0], m.vertices[i].pos[1], m.vertices[i].pos[2]); };
    Vec3 middle = Vec3::sZero();
    for (const Ring &r : rings)
        middle += r.centre;
    middle /= float(rings.size());
    float outward = 0;
    for (size_t i = 0; i < m.indices.size(); i += 3) {
        uint32_t a = m.indices[i], b = m.indices[i + 1], c = m.indices[i + 2];
        Vec3 fn = (pos(b) - pos(a)).Cross(pos(c) - pos(a));
        outward += fn.Dot((pos(a) + pos(b) + pos(c)) / 3.0f - middle);
        normals[a] += fn;
        normals[b] += fn;
        normals[c] += fn;
    }
    if (outward < 0) {
        for (size_t i = 0; i < m.indices.size(); i += 3)
            std::swap(m.indices[i + 1], m.indices[i + 2]);
    }
    for (size_t i = 0; i < m.vertices.size(); ++i) {
        Vec3 nrm = normals[i].NormalizedOr(Vec3::sAxisY()) * (outward < 0 ? -1.0f : 1.0f);
        m.vertices[i].normal[0] = nrm.GetX();
        m.vertices[i].normal[1] = nrm.GetY();
        m.vertices[i].normal[2] = nrm.GetZ();
    }
    return m;
}

void axes(Vec3 dir, Vec3 &u, Vec3 &v)
{
    Vec3 d = dir.Normalized();
    Vec3 ref = std::fabs(d.GetZ()) < 0.9f ? Vec3::sAxisZ() : Vec3::sAxisX();
    u = ref.Cross(d).Normalized();
    v = d.Cross(u);
}

// A limb segment: round at both ends, radius changing from ra to rb, with an optional bulge
// part way along (muscle belly).
MeshData limb(Vec3 a, Vec3 b, float ra, float rb, float bulge = 0.0f, float bulgeAt = 0.35f, float flatten = 1.0f)
{
    Vec3 d = b - a;
    float len = d.Length();
    Vec3 dir = d / len, u, v;
    axes(dir, u, v);
    std::vector<Ring> rings;
    const int capRings = 5;
    for (int k = 0; k <= capRings; ++k) {
        float t = 0.5f * kPi * float(k) / float(capRings);
        float r = ra * std::sin(t);
        rings.push_back({a - dir * (ra * std::cos(t)), std::max(r, 1e-4f), std::max(r * flatten, 1e-4f)});
    }
    const int body = 8;
    for (int k = 1; k < body; ++k) {
        float s = float(k) / float(body);
        float r = ra + (rb - ra) * s + bulge * std::exp(-std::pow((s - bulgeAt) / 0.28f, 2.0f));
        rings.push_back({a + d * s, r, r * flatten});
    }
    for (int k = capRings; k >= 0; --k) {
        float t = 0.5f * kPi * float(k) / float(capRings);
        float r = rb * std::sin(t);
        rings.push_back({b + dir * (rb * std::cos(t)), std::max(r, 1e-4f), std::max(r * flatten, 1e-4f)});
    }
    return loft(rings, u, v);
}

MeshData ellipsoid(Vec3 centre, Vec3 radii, int rings = 14, float roundness = 2.0f)
{
    std::vector<Ring> rs;
    for (int k = 0; k <= rings; ++k) {
        float t = kPi * float(k) / float(rings);
        float s = std::max(std::sin(t), 1e-3f);
        rs.push_back({centre + Vec3(0, radii.GetY() * std::cos(t), 0), radii.GetX() * s, radii.GetZ() * s});
    }
    return loft(rs, Vec3::sAxisX(), Vec3::sAxisZ(), roundness);
}

// Torso cross-sections in rest-pose world space: height, half width, half depth, front offset.
struct TorsoSection {
    float y, w, d, z;
};

const TorsoSection kTorso[] = {
    {0.835f, 0.060f, 0.050f, 0.000f}, {0.850f, 0.115f, 0.085f, 0.000f}, {0.885f, 0.150f, 0.100f, -0.005f},
    {0.940f, 0.168f, 0.108f, -0.010f}, {0.990f, 0.160f, 0.100f, -0.010f}, {1.040f, 0.145f, 0.092f, -0.005f},
    {1.090f, 0.136f, 0.090f, 0.000f},  {1.140f, 0.142f, 0.095f, 0.002f},  {1.200f, 0.156f, 0.105f, 0.008f},
    {1.270f, 0.170f, 0.113f, 0.012f},  {1.340f, 0.176f, 0.112f, 0.008f},  {1.400f, 0.172f, 0.100f, 0.000f},
    {1.440f, 0.155f, 0.088f, -0.008f}, {1.470f, 0.115f, 0.070f, -0.010f}, {1.490f, 0.060f, 0.045f, -0.010f},
};

TorsoSection torsoAt(float y)
{
    const int n = int(std::size(kTorso));
    if (y <= kTorso[0].y)
        return kTorso[0];
    for (int i = 0; i + 1 < n; ++i) {
        if (y <= kTorso[i + 1].y) {
            float t = (y - kTorso[i].y) / (kTorso[i + 1].y - kTorso[i].y);
            const TorsoSection &a = kTorso[i], &b = kTorso[i + 1];
            return TorsoSection{y, a.w + (b.w - a.w) * t, a.d + (b.d - a.d) * t, a.z + (b.z - a.z) * t};
        }
    }
    return kTorso[n - 1];
}

// A thin rounded-rectangle panel following the torso surface at height y, x from the midline,
// on the front (facing = 1) or the back (facing = -1). Its rim sinks just below the skin.
MeshData torsoPanel(float x, float y, float halfWidth, float halfHeight, float facing, Vec3 pivot)
{
    const float roundness = 2.6f, raised = 0.007f, rim = -0.002f;
    auto surface = [&](float px, float py) {
        TorsoSection s = torsoAt(py);
        float across = std::pow(std::min(std::fabs(px) / s.w, 1.0f), roundness);
        return s.z + facing * s.d * std::pow(std::max(1.0f - across, 0.0f), 1.0f / roundness);
    };
    const int n = 16;
    MeshData m;
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            float u = 2.0f * float(i) / float(n) - 1.0f, v = 2.0f * float(j) / float(n) - 1.0f;
            float edge = std::pow(std::pow(std::fabs(u), 6.0f) + std::pow(std::fabs(v), 6.0f), 1.0f / 6.0f);
            float lift = rim + (raised - rim) * std::sqrt(std::max(1.0f - edge * edge * edge, 0.0f));
            if (edge > 1.0f) {
                u /= edge;
                v /= edge;
            }
            float px = x + u * halfWidth, py = y + v * halfHeight;
            Vec3 p = Vec3(px, py, surface(px, py) + facing * lift) - pivot;
            m.vertices.push_back({{p.GetX(), p.GetY(), p.GetZ()}, {0, 0, 0}});
        }
    }
    const uint32_t row = n + 1;
    for (uint32_t j = 0; j < uint32_t(n); ++j) {
        for (uint32_t i = 0; i < uint32_t(n); ++i) {
            uint32_t a = j * row + i, b = a + 1, c = a + row, d = c + 1;
            if (facing > 0)
                m.indices.insert(m.indices.end(), {a, b, c, b, d, c});
            else
                m.indices.insert(m.indices.end(), {a, c, b, b, c, d});
        }
    }
    std::vector<Vec3> normals(m.vertices.size(), Vec3::sZero());
    auto pos = [&](uint32_t i) { return Vec3(m.vertices[i].pos[0], m.vertices[i].pos[1], m.vertices[i].pos[2]); };
    for (size_t i = 0; i < m.indices.size(); i += 3) {
        uint32_t a = m.indices[i], b = m.indices[i + 1], c = m.indices[i + 2];
        Vec3 fn = (pos(b) - pos(a)).Cross(pos(c) - pos(a));
        normals[a] += fn;
        normals[b] += fn;
        normals[c] += fn;
    }
    for (size_t i = 0; i < m.vertices.size(); ++i) {
        Vec3 nrm = normals[i].NormalizedOr(Vec3(0, 0, facing));
        m.vertices[i].normal[0] = nrm.GetX();
        m.vertices[i].normal[1] = nrm.GetY();
        m.vertices[i].normal[2] = nrm.GetZ();
    }
    return m;
}

// The part of the torso between two heights. It reaches `overlap` into its neighbours but
// shrinks slightly there, so the neighbour's surface covers it without flicker.
MeshData torsoSlice(float y0, float y1, Vec3 pivot, float overlap = 0.035f)
{
    std::vector<Ring> rings;
    bool bottom = y0 <= kTorso[0].y, top = y1 >= kTorso[std::size(kTorso) - 1].y;
    float lo = bottom ? y0 : y0 - overlap, hi = top ? y1 : y1 + overlap;
    const int steps = 12;
    for (int k = 0; k <= steps; ++k) {
        float y = lo + (hi - lo) * float(k) / float(steps);
        TorsoSection s = torsoAt(y);
        float inset = (y < y0 || y > y1) ? 0.93f : 1.0f;
        rings.push_back({Vec3(0, y, s.z) - pivot, s.w * inset, s.d * inset});
    }
    return loft(rings, Vec3::sAxisX(), Vec3::sAxisZ(), 2.6f, 36);
}

MeshData mirrored(const MeshData &src)
{
    MeshData m = src;
    for (Vertex &v : m.vertices) {
        v.pos[0] = -v.pos[0];
        v.normal[0] = -v.normal[0];
    }
    for (size_t i = 0; i < m.indices.size(); i += 3)
        std::swap(m.indices[i + 1], m.indices[i + 2]);
    return m;
}

} // namespace

MannequinMeshes mannequinMeshes(const CharacterDef &def)
{
    MannequinMeshes out;
    auto &body = out.body;
    auto &trim = out.trim;
    auto pivot = [&](Part p) { return def.part(p).pivot; };
    auto local = [&](Part p, Vec3 world) { return world - pivot(p); };

    // Torso slices overlap a little so the body stays closed when the spine bends.
    const float spine[] = {0.835f, pivot(Part::LowerSpine).GetY(), pivot(Part::MiddleSpine).GetY(),
                           pivot(Part::UpperSpine).GetY(), 1.49f};
    const Part slices[] = {Part::Pelvis, Part::LowerSpine, Part::MiddleSpine, Part::UpperSpine};
    for (int i = 0; i < 4; ++i)
        body[idx(slices[i])] = torsoSlice(spine[i], spine[i + 1], pivot(slices[i]));

    Vec3 neckBase(0, 1.45f, -0.015f), neckTop(0, 1.6f, 0.0f);
    body[idx(Part::Neck)] = limb(local(Part::Neck, neckBase), local(Part::Neck, neckTop), 0.062f, 0.055f);
    body[idx(Part::Head)] = ellipsoid(local(Part::Head, Vec3(0, 1.672f, 0.015f)), Vec3(0.079f, 0.108f, 0.096f), 18);

    // Paired pads down the chest and abdomen, and over the shoulder blades.
    const struct {
        Part part;
        float x, y, w, h, facing;
    } pads[] = {
        {Part::UpperSpine, 0.072f, 1.360f, 0.060f, 0.055f, 1.0f},
        {Part::MiddleSpine, 0.060f, 1.226f, 0.052f, 0.042f, 1.0f},
        {Part::LowerSpine, 0.048f, 1.102f, 0.044f, 0.036f, 1.0f},
        {Part::UpperSpine, 0.078f, 1.370f, 0.060f, 0.065f, -1.0f},
    };
    for (const auto &pad : pads)
        for (float side : {1.0f, -1.0f})
            trim[idx(pad.part)].append(torsoPanel(pad.x * side, pad.y, pad.w, pad.h, pad.facing, pivot(pad.part)));

    // Limbs are built for the left side; the right side is their mirror image.
    {
        Limb arm = armOf(Side::Left);
        Limb leg = legOf(Side::Left);
        MannequinMeshes parts;
        auto cap = [&](Part p, Vec3 at, float radius) {
            parts.trim[idx(p)].append(ellipsoid(local(p, at), Vec3::sReplicate(radius), 12));
        };

        Vec3 shoulder = pivot(arm.upper), elbow = pivot(arm.lower), wrist = pivot(arm.end);
        parts.body[idx(arm.shoulderOrHip)] =
            limb(local(arm.shoulderOrHip, Vec3(0.05f, 1.455f, -0.015f)),
                 local(arm.shoulderOrHip, shoulder + Vec3(-0.01f, 0.0f, 0)), 0.042f, 0.056f, 0.0f, 0.5f, 0.85f);
        parts.body[idx(arm.upper)] =
            limb(local(arm.upper, shoulder + Vec3(0, -0.01f, 0)), local(arm.upper, elbow), 0.052f, 0.037f, 0.006f);
        parts.body[idx(arm.lower)] =
            limb(local(arm.lower, elbow), local(arm.lower, wrist), 0.038f, 0.025f, 0.007f, 0.25f, 0.85f);
        cap(arm.upper, shoulder + Vec3(0.004f, 0.004f, 0), 0.061f);
        cap(arm.lower, elbow, 0.042f);

        // A white cuff at the wrist, then the hand in the trim colour.
        parts.body[idx(arm.end)] = limb(local(arm.end, wrist + Vec3(0, 0.006f, 0)),
                                        local(arm.end, wrist + Vec3(0.001f, -0.018f, 0)), 0.027f, 0.028f);
        MeshData hand = limb(local(arm.end, wrist + Vec3(0.002f, -0.02f, 0)),
                             local(arm.end, wrist + Vec3(0.006f, -0.135f, 0.005f)), 0.026f, 0.026f, 0.008f, 0.45f,
                             1.0f);
        hand.append(ellipsoid(local(arm.end, wrist + Vec3(0.004f, -0.075f, 0.002f)), Vec3(0.017f, 0.06f, 0.042f)));
        parts.trim[idx(arm.end)] = std::move(hand);

        Vec3 hip = pivot(leg.upper), knee = pivot(leg.lower), ankle = pivot(leg.end);
        parts.body[idx(leg.upper)] = limb(local(leg.upper, hip + Vec3(0.005f, 0.0f, 0)), local(leg.upper, knee),
                                          0.082f, 0.052f, 0.01f, 0.3f);
        parts.body[idx(leg.lower)] =
            limb(local(leg.lower, knee), local(leg.lower, ankle), 0.052f, 0.032f, 0.012f, 0.28f);
        cap(leg.lower, knee + Vec3(0, 0, 0.008f), 0.058f);
        cap(leg.end, ankle + Vec3(0, 0.004f, -0.004f), 0.039f);

        std::vector<Ring> shoe;
        const float sole = 0.0f;
        const float foot[][4] = {
            // z, half width, half height, centre height above the sole
            {-0.075f, 0.012f, 0.020f, 0.032f}, {-0.065f, 0.032f, 0.040f, 0.045f}, {-0.035f, 0.040f, 0.048f, 0.052f},
            {0.020f, 0.043f, 0.042f, 0.045f},  {0.090f, 0.047f, 0.030f, 0.032f},  {0.150f, 0.045f, 0.022f, 0.024f},
            {0.180f, 0.036f, 0.018f, 0.020f},  {0.195f, 0.018f, 0.012f, 0.016f}};
        for (const auto &f : foot)
            shoe.push_back({local(leg.end, Vec3(ankle.GetX(), sole + f[3], f[0])), f[1], f[2]});
        parts.body[idx(leg.end)] = loft(shoe, Vec3::sAxisX(), Vec3::sAxisY(), 2.4f, 28);

        for (Part p : {arm.shoulderOrHip, arm.upper, arm.lower, arm.end, leg.upper, leg.lower, leg.end}) {
            body[idx(mirrorPart(p))] = mirrored(parts.body[idx(p)]);
            body[idx(p)] = std::move(parts.body[idx(p)]);
            trim[idx(mirrorPart(p))] = mirrored(parts.trim[idx(p)]);
            trim[idx(p)] = std::move(parts.trim[idx(p)]);
        }
    }
    return out;
}

} // namespace rd
