#pragma once

#include "core/MathUtil.h"
#include "render/GL.h"

#include <vector>

namespace rd {

struct Vertex {
    float pos[3];
    float normal[3];
};

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;

    void append(const MeshData &o);
};

class Mesh {
public:
    Mesh() = default;
    explicit Mesh(const MeshData &data) { upload(data); }
    ~Mesh();
    Mesh(const Mesh &) = delete;
    Mesh &operator=(const Mesh &) = delete;
    Mesh(Mesh &&o) noexcept;
    Mesh &operator=(Mesh &&o) noexcept;

    void upload(const MeshData &data);
    // New vertex positions for a mesh whose triangles stay the same.
    void updateVertices(const std::vector<Vertex> &vertices);
    void draw() const;
    bool valid() const { return mVao != 0; }

private:
    void release();
    GLuint mVao = 0, mVbo = 0, mEbo = 0;
    GLsizei mCount = 0;
};

MeshData capsuleMesh(Vec3 a, Vec3 b, float radius, int segments = 20, int rings = 6);
MeshData sphereMesh(Vec3 centre, float radius, int segments = 20, int rings = 12);
MeshData boxMesh(Vec3 centre, Vec3 halfExtent, float bevel = 0.0f);
MeshData quadMesh(float halfSize);

} // namespace rd
