#pragma once

#include "render/Meshes.h"

#include <string>
#include <vector>

namespace rd {

struct DrawItem {
    const Mesh *mesh = nullptr;
    Mat44 model = Mat44::sIdentity();
    Vec4 colour = Vec4(1, 1, 1, 1); // sRGB, alpha < 1 draws see-through
    GLuint texture = 0;             // multiplies the colour
    float cutoff = 0.0f;            // texels less opaque than this are not drawn
    uint32_t first = 0, count = 0;  // part of the mesh's triangles; all of them when count is 0
};

struct LineVertex {
    float pos[3];
    uint32_t colour; // 0xAABBGGRR
};

class LineList {
public:
    void add(Vec3 a, Vec3 b, uint32_t colour);
    void circle(Vec3 centre, Vec3 normal, float radius, uint32_t colour, int segments = 32);
    void box(Vec3 centre, Vec3 halfExtent, uint32_t colour);
    void arrow(Vec3 from, Vec3 to, uint32_t colour);
    void clear() { mVerts.clear(); }
    const std::vector<LineVertex> &vertices() const { return mVerts; }

private:
    std::vector<LineVertex> mVerts;
};

struct RenderView {
    Mat44 view = Mat44::sIdentity();
    Mat44 proj = Mat44::sIdentity();
    Vec3 eye = Vec3::sZero();
    int width = 1;
    int height = 1;
};

struct RenderSettings {
    bool shadows = true;
    bool grid = true;
    Vec3 shadowFocus = Vec3::sZero();
    float shadowRadius = 5.0f;
    Vec3 background = Vec3(0.47f, 0.48f, 0.50f);
};

struct RenderList {
    std::vector<DrawItem> opaque;
    std::vector<DrawItem> translucent;
    LineList lines;   // depth tested
    LineList overlay; // drawn on top of everything
};

Mat44 perspectiveGL(float fovY, float aspect, float zNear, float zFar);
Mat44 orthoGL(float l, float r, float b, float t, float zNear, float zFar);

// Draws the 3D scene into an offscreen, multisampled target that the UI shows as an image.
class Renderer {
public:
    Renderer() = default;
    ~Renderer();
    Renderer(const Renderer &) = delete;
    Renderer &operator=(const Renderer &) = delete;

    bool init(std::string &error);
    void render(const RenderView &view, const RenderList &list, const RenderSettings &settings);
    GLuint texture() const { return mResolveTex; }
    // Reads back the last rendered image, top row first, 8-bit RGB.
    void readPixels(std::vector<uint8_t> &rgb, int &width, int &height) const;

private:
    void resize(int width, int height);
    void drawLines(const LineList &lines, const Mat44 &viewProj);

    GLuint mMeshProgram = 0, mDepthProgram = 0, mLineProgram = 0;
    GLuint mMsFbo = 0, mMsColour = 0, mMsDepth = 0;
    GLuint mResolveFbo = 0, mResolveTex = 0;
    GLuint mShadowFbo = 0, mShadowTex = 0;
    GLuint mLineVao = 0, mLineVbo = 0;
    Mesh mGround;
    int mWidth = 0, mHeight = 0;
    int mSamples = 4;
    static constexpr int kShadowSize = 2048;
};

} // namespace rd
