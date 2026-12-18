#include "render/Meshes.h"

#include <cmath>
#include <utility>

namespace rd {

void MeshData::append(const MeshData &o)
{
    uint32_t base = uint32_t(vertices.size());
    vertices.insert(vertices.end(), o.vertices.begin(), o.vertices.end());
    for (uint32_t i : o.indices)
        indices.push_back(base + i);
}

Mesh::~Mesh() { release(); }

Mesh::Mesh(Mesh &&o) noexcept
    : mVao(std::exchange(o.mVao, 0)), mVbo(std::exchange(o.mVbo, 0)), mEbo(std::exchange(o.mEbo, 0)),
      mCount(std::exchange(o.mCount, 0))
{
}

Mesh &Mesh::operator=(Mesh &&o) noexcept
{
    if (this != &o) {
        release();
        mVao = std::exchange(o.mVao, 0);
        mVbo = std::exchange(o.mVbo, 0);
        mEbo = std::exchange(o.mEbo, 0);
        mCount = std::exchange(o.mCount, 0);
    }
    return *this;
}

void Mesh::release()
{
    if (mVao) {
        glDeleteVertexArrays(1, &mVao);
        glDeleteBuffers(1, &mVbo);
        glDeleteBuffers(1, &mEbo);
    }
    mVao = mVbo = mEbo = 0;
    mCount = 0;
}

void Mesh::upload(const MeshData &data)
{
    release();
    glGenVertexArrays(1, &mVao);
    glGenBuffers(1, &mVbo);
    glGenBuffers(1, &mEbo);
    glBindVertexArray(mVao);
    glBindBuffer(GL_ARRAY_BUFFER, mVbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(data.vertices.size() * sizeof(Vertex)), data.vertices.data(),
                 GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mEbo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(data.indices.size() * sizeof(uint32_t)), data.indices.data(),
                 GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void *>(offsetof(Vertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void *>(offsetof(Vertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void *>(offsetof(Vertex, uv)));
    glBindVertexArray(0);
    mCount = GLsizei(data.indices.size());
}

void Mesh::updateVertices(const std::vector<Vertex> &vertices)
{
    glBindBuffer(GL_ARRAY_BUFFER, mVbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size() * sizeof(Vertex)), vertices.data(), GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void Mesh::draw() const
{
    if (!mVao)
        return;
    glBindVertexArray(mVao);
    glDrawElements(GL_TRIANGLES, mCount, GL_UNSIGNED_INT, nullptr);
}

void Mesh::draw(uint32_t first, uint32_t count) const
{
    if (!mVao)
        return;
    glBindVertexArray(mVao);
    glDrawElements(GL_TRIANGLES, GLsizei(count), GL_UNSIGNED_INT,
                   reinterpret_cast<const void *>(size_t(first) * sizeof(uint32_t)));
}

Texture::~Texture()
{
    if (mId)
        glDeleteTextures(1, &mId);
}

void Texture::upload(int width, int height, const uint8_t *rgba)
{
    if (!mId)
        glGenTextures(1, &mId);
    glBindTexture(GL_TEXTURE_2D, mId);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GLint(GL_SRGB8_ALPHA8), width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GLint(GL_LINEAR_MIPMAP_LINEAR));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GLint(GL_LINEAR));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GLint(GL_REPEAT));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GLint(GL_REPEAT));
    glBindTexture(GL_TEXTURE_2D, 0);
}

namespace {

Vertex vertex(Vec3 p, Vec3 n)
{
    return Vertex{{p.GetX(), p.GetY(), p.GetZ()}, {n.GetX(), n.GetY(), n.GetZ()}};
}

void basis(Vec3 axis, Vec3 &u, Vec3 &v)
{
    u = axis.GetNormalizedPerpendicular();
    v = axis.Cross(u);
}

// Rows of rings around `axis`; each row has its own centre and polar angle measured from +axis.
struct Row {
    Vec3 centre;
    float phi;
};

MeshData lathe(const std::vector<Row> &rows, Vec3 axis, float radius, int segments)
{
    MeshData m;
    Vec3 u, v;
    basis(axis, u, v);
    for (const Row &row : rows) {
        float s = std::sin(row.phi), c = std::cos(row.phi);
        for (int j = 0; j <= segments; ++j) {
            float t = 2.0f * kPi * float(j) / float(segments);
            Vec3 n = u * (s * std::cos(t)) + v * (s * std::sin(t)) + axis * c;
            m.vertices.push_back(vertex(row.centre + n * radius, n));
        }
    }
    uint32_t stride = uint32_t(segments + 1);
    for (uint32_t r = 0; r + 1 < rows.size(); ++r) {
        for (uint32_t j = 0; j < uint32_t(segments); ++j) {
            uint32_t a = r * stride + j, b = a + stride;
            m.indices.insert(m.indices.end(), {a, b, a + 1, a + 1, b, b + 1});
        }
    }
    return m;
}

} // namespace

MeshData capsuleMesh(Vec3 a, Vec3 b, float radius, int segments, int rings)
{
    Vec3 d = b - a;
    if (d.Length() < 1e-5f)
        return sphereMesh(a, radius, segments, rings * 2);
    Vec3 axis = d.Normalized();
    std::vector<Row> rows;
    for (int k = 0; k <= rings; ++k)
        rows.push_back({b, 0.5f * kPi * float(k) / float(rings)});
    for (int k = 0; k <= rings; ++k)
        rows.push_back({a, 0.5f * kPi + 0.5f * kPi * float(k) / float(rings)});
    return lathe(rows, axis, radius, segments);
}

MeshData sphereMesh(Vec3 centre, float radius, int segments, int rings)
{
    std::vector<Row> rows;
    for (int k = 0; k <= rings; ++k)
        rows.push_back({centre, kPi * float(k) / float(rings)});
    return lathe(rows, Vec3::sAxisY(), radius, segments);
}

MeshData boxMesh(Vec3 centre, Vec3 h, float)
{
    MeshData m;
    const Vec3 axes[3] = {Vec3::sAxisX(), Vec3::sAxisY(), Vec3::sAxisZ()};
    for (int a = 0; a < 3; ++a) {
        for (float sign : {1.0f, -1.0f}) {
            Vec3 n = axes[a] * sign;
            Vec3 t1 = axes[(a + 1) % 3] * sign;
            Vec3 t2 = axes[(a + 2) % 3];
            Vec3 c = centre + n * (h * axes[a]).Length();
            float e1 = (h * axes[(a + 1) % 3]).Length(), e2 = (h * axes[(a + 2) % 3]).Length();
            uint32_t base = uint32_t(m.vertices.size());
            m.vertices.push_back(vertex(c - t1 * e1 - t2 * e2, n));
            m.vertices.push_back(vertex(c + t1 * e1 - t2 * e2, n));
            m.vertices.push_back(vertex(c + t1 * e1 + t2 * e2, n));
            m.vertices.push_back(vertex(c - t1 * e1 + t2 * e2, n));
            m.indices.insert(m.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
        }
    }
    return m;
}

MeshData quadMesh(float s)
{
    MeshData m;
    Vec3 n = Vec3::sAxisY();
    m.vertices = {vertex(Vec3(-s, 0, -s), n), vertex(Vec3(s, 0, -s), n), vertex(Vec3(s, 0, s), n),
                  vertex(Vec3(-s, 0, s), n)};
    m.indices = {0, 2, 1, 0, 3, 2};
    return m;
}

} // namespace rd
