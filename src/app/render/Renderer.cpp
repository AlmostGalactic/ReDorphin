#include "render/Renderer.h"

#include <algorithm>
#include <cmath>

namespace rd {

namespace {

void drawItem(const DrawItem &d)
{
    if (d.count)
        d.mesh->draw(d.first, d.count);
    else
        d.mesh->draw();
}

const char *kMeshVS = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
uniform mat4 uModel;
uniform mat4 uViewProj;
uniform mat4 uLightViewProj;
out vec2 vUV;
out vec3 vWorld;
out vec3 vNormal;
out vec4 vLight;
void main()
{
    vec4 w = uModel * vec4(aPos, 1.0);
    vWorld = w.xyz;
    vNormal = mat3(uModel) * aNormal;
    vLight = uLightViewProj * w;
    vUV = aUV;
    gl_Position = uViewProj * w;
}
)";

const char *kMeshFS = R"(#version 330 core
in vec3 vWorld;
in vec3 vNormal;
in vec4 vLight;
in vec2 vUV;
uniform vec4 uColour;
uniform int uTextured;
uniform float uCutoff;
uniform sampler2D uTex;
uniform vec3 uLightDir;
uniform vec3 uEye;
uniform vec3 uFog;
uniform int uGround;
uniform int uShadows;
uniform float uTexel;
uniform sampler2DShadow uShadowMap;
out vec4 oColour;

vec3 toLinear(vec3 c) { return pow(c, vec3(2.2)); }

float shadow(vec3 n)
{
    if (uShadows == 0)
        return 1.0;
    vec3 p = vLight.xyz / vLight.w * 0.5 + 0.5;
    if (p.z > 1.0 || p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0)
        return 1.0;
    float bias = 0.0008 + 0.002 * (1.0 - max(dot(n, -uLightDir), 0.0));
    float s = 0.0;
    for (int x = -2; x <= 2; ++x)
        for (int y = -2; y <= 2; ++y)
            s += texture(uShadowMap, vec3(p.xy + vec2(x, y) * uTexel, p.z - bias));
    return s / 25.0;
}

float gridLine(vec2 p, float width)
{
    vec2 g = abs(fract(p - 0.5) - 0.5) / (fwidth(p) * width);
    return 1.0 - min(min(g.x, g.y), 1.0);
}

void main()
{
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing)
        n = -n;
    vec3 base = toLinear(uColour.rgb);
    if (uTextured == 1) {
        vec4 t = texture(uTex, vUV);
        if (t.a < uCutoff)
            discard;
        base *= t.rgb;
    }
    float dist = length(vWorld - uEye);
    if (uGround == 1) {
        float fade = exp(-dist * 0.04);
        float minor = gridLine(vWorld.xz * 4.0, 1.0) * 0.25;
        float major = gridLine(vWorld.xz, 1.2);
        float g = max(minor, major) * fade;
        base = mix(base, toLinear(vec3(0.62, 0.64, 0.66)), g * 0.55);
        float ax = 1.0 - min(abs(vWorld.z) / (fwidth(vWorld.z) * 1.5), 1.0);
        float az = 1.0 - min(abs(vWorld.x) / (fwidth(vWorld.x) * 1.5), 1.0);
        base = mix(base, toLinear(vec3(0.80, 0.33, 0.30)), ax * fade * 0.8);
        base = mix(base, toLinear(vec3(0.30, 0.45, 0.85)), az * fade * 0.8);
    }
    float sh = shadow(n);
    vec3 sky = toLinear(vec3(0.70, 0.76, 0.85));
    vec3 bounce = toLinear(vec3(0.40, 0.37, 0.34));
    vec3 ambient = mix(bounce, sky, n.y * 0.5 + 0.5) * 0.45;
    float ndl = max(dot(n, -uLightDir), 0.0);
    vec3 v = normalize(uEye - vWorld);
    vec3 h = normalize(v - uLightDir);
    float spec = pow(max(dot(n, h), 0.0), 40.0) * 0.12 * sh * float(uGround == 0);
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.18 * float(uGround == 0);
    vec3 c = base * (ambient + vec3(1.0, 0.95, 0.88) * ndl * sh * 1.05) + vec3(spec) + sky * rim;
    float fog = 1.0 - exp(-max(dist - 12.0, 0.0) * 0.035);
    c = mix(c, toLinear(uFog), fog);
    oColour = vec4(pow(c, vec3(1.0 / 2.2)), uColour.a);
}
)";

const char *kDepthVS = R"(#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uModel;
uniform mat4 uLightViewProj;
void main() { gl_Position = uLightViewProj * uModel * vec4(aPos, 1.0); }
)";

const char *kDepthFS = R"(#version 330 core
void main() {}
)";

const char *kLineVS = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColour;
uniform mat4 uViewProj;
out vec4 vColour;
void main()
{
    vColour = aColour;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)";

const char *kLineFS = R"(#version 330 core
in vec4 vColour;
out vec4 oColour;
void main() { oColour = vColour; }
)";

GLuint compile(GLenum type, const char *src, std::string &error)
{
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        error = log;
        glDeleteShader(s);
        return 0;
    }
    return s;
}

GLuint program(const char *vs, const char *fs, std::string &error)
{
    GLuint v = compile(GL_VERTEX_SHADER, vs, error);
    if (!v)
        return 0;
    GLuint f = compile(GL_FRAGMENT_SHADER, fs, error);
    if (!f) {
        glDeleteShader(v);
        return 0;
    }
    GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        error = log;
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

void setMat(GLuint prog, const char *name, const Mat44 &m)
{
    JPH::Float4 f[4];
    m.StoreFloat4x4(f);
    glUniformMatrix4fv(glGetUniformLocation(prog, name), 1, GL_FALSE, &f[0].x);
}

void setVec3(GLuint prog, const char *name, Vec3 v)
{
    float f[3] = {v.GetX(), v.GetY(), v.GetZ()};
    glUniform3fv(glGetUniformLocation(prog, name), 1, f);
}

void setVec4(GLuint prog, const char *name, Vec4 v)
{
    float f[4] = {v.GetX(), v.GetY(), v.GetZ(), v.GetW()};
    glUniform4fv(glGetUniformLocation(prog, name), 1, f);
}

} // namespace

Mat44 perspectiveGL(float fovY, float aspect, float n, float f)
{
    float t = 1.0f / std::tan(0.5f * fovY);
    return Mat44(Vec4(t / aspect, 0, 0, 0), Vec4(0, t, 0, 0), Vec4(0, 0, (f + n) / (n - f), -1),
                 Vec4(0, 0, 2.0f * f * n / (n - f), 0));
}

Mat44 orthoGL(float l, float r, float b, float t, float n, float f)
{
    return Mat44(Vec4(2.0f / (r - l), 0, 0, 0), Vec4(0, 2.0f / (t - b), 0, 0), Vec4(0, 0, -2.0f / (f - n), 0),
                 Vec4(-(r + l) / (r - l), -(t + b) / (t - b), -(f + n) / (f - n), 1));
}

void LineList::add(Vec3 a, Vec3 b, uint32_t colour)
{
    mVerts.push_back({{a.GetX(), a.GetY(), a.GetZ()}, colour});
    mVerts.push_back({{b.GetX(), b.GetY(), b.GetZ()}, colour});
}

void LineList::circle(Vec3 centre, Vec3 normal, float radius, uint32_t colour, int segments)
{
    Vec3 u = normal.GetNormalizedPerpendicular();
    Vec3 v = normal.Normalized().Cross(u);
    Vec3 prev = centre + u * radius;
    for (int i = 1; i <= segments; ++i) {
        float t = 2.0f * kPi * float(i) / float(segments);
        Vec3 p = centre + (u * std::cos(t) + v * std::sin(t)) * radius;
        add(prev, p, colour);
        prev = p;
    }
}

void LineList::box(Vec3 c, Vec3 h, uint32_t colour)
{
    auto corner = [&](int i) {
        return c + Vec3(i & 1 ? h.GetX() : -h.GetX(), i & 2 ? h.GetY() : -h.GetY(), i & 4 ? h.GetZ() : -h.GetZ());
    };
    for (int i = 0; i < 8; ++i)
        for (int bit : {1, 2, 4})
            if (!(i & bit))
                add(corner(i), corner(i | bit), colour);
}

void LineList::arrow(Vec3 from, Vec3 to, uint32_t colour)
{
    add(from, to, colour);
    Vec3 d = to - from;
    float len = d.Length();
    if (len < 1e-4f)
        return;
    Vec3 dir = d / len;
    Vec3 side = dir.GetNormalizedPerpendicular();
    Vec3 side2 = dir.Cross(side);
    float head = std::min(0.12f, len * 0.3f);
    for (Vec3 s : {side, -side, side2, -side2})
        add(to, to - dir * head + s * (head * 0.45f), colour);
}

Renderer::~Renderer()
{
    if (mMeshProgram) {
        glDeleteProgram(mMeshProgram);
        glDeleteProgram(mDepthProgram);
        glDeleteProgram(mLineProgram);
    }
    resize(0, 0);
    if (mShadowFbo) {
        glDeleteFramebuffers(1, &mShadowFbo);
        glDeleteTextures(1, &mShadowTex);
    }
    if (mLineVao) {
        glDeleteVertexArrays(1, &mLineVao);
        glDeleteBuffers(1, &mLineVbo);
    }
}

bool Renderer::init(std::string &error)
{
    mMeshProgram = program(kMeshVS, kMeshFS, error);
    mDepthProgram = mMeshProgram ? program(kDepthVS, kDepthFS, error) : 0;
    mLineProgram = mDepthProgram ? program(kLineVS, kLineFS, error) : 0;
    if (!mLineProgram)
        return false;

    glGenTextures(1, &mShadowTex);
    glBindTexture(GL_TEXTURE_2D, mShadowTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GLint(GL_DEPTH_COMPONENT24), kShadowSize, kShadowSize, 0, GL_DEPTH_COMPONENT,
                 GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const float white[4] = {1, 1, 1, 1};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, white);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &mShadowFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, mShadowFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, mShadowTex, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) {
        error = "shadow framebuffer incomplete";
        return false;
    }

    glGenVertexArrays(1, &mLineVao);
    glGenBuffers(1, &mLineVbo);
    glBindVertexArray(mLineVao);
    glBindBuffer(GL_ARRAY_BUFFER, mLineVbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex), reinterpret_cast<void *>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(LineVertex),
                          reinterpret_cast<void *>(offsetof(LineVertex, colour)));
    glBindVertexArray(0);

    mGround.upload(quadMesh(200.0f));
    return true;
}

void Renderer::resize(int width, int height)
{
    if (width == mWidth && height == mHeight)
        return;
    if (mMsFbo) {
        glDeleteFramebuffers(1, &mMsFbo);
        glDeleteRenderbuffers(1, &mMsColour);
        glDeleteRenderbuffers(1, &mMsDepth);
        glDeleteFramebuffers(1, &mResolveFbo);
        glDeleteTextures(1, &mResolveTex);
        mMsFbo = mMsColour = mMsDepth = mResolveFbo = mResolveTex = 0;
    }
    mWidth = width;
    mHeight = height;
    if (width <= 0 || height <= 0)
        return;

    glGenRenderbuffers(1, &mMsColour);
    glBindRenderbuffer(GL_RENDERBUFFER, mMsColour);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, mSamples, GL_RGBA8, width, height);
    glGenRenderbuffers(1, &mMsDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, mMsDepth);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, mSamples, GL_DEPTH24_STENCIL8, width, height);
    glGenFramebuffers(1, &mMsFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, mMsFbo);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, mMsColour);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, mMsDepth);

    glGenTextures(1, &mResolveTex);
    glBindTexture(GL_TEXTURE_2D, mResolveTex);
    glTexImage2D(GL_TEXTURE_2D, 0, GLint(GL_RGBA8), width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenFramebuffers(1, &mResolveFbo);
    glBindFramebuffer(GL_FRAMEBUFFER, mResolveFbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, mResolveTex, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Renderer::drawLines(const LineList &lines, const Mat44 &viewProj)
{
    const auto &v = lines.vertices();
    if (v.empty())
        return;
    glUseProgram(mLineProgram);
    setMat(mLineProgram, "uViewProj", viewProj);
    glBindVertexArray(mLineVao);
    glBindBuffer(GL_ARRAY_BUFFER, mLineVbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(v.size() * sizeof(LineVertex)), v.data(), GL_DYNAMIC_DRAW);
    glDrawArrays(GL_LINES, 0, GLsizei(v.size()));
}

void Renderer::render(const RenderView &view, const RenderList &list, const RenderSettings &settings)
{
    resize(std::max(view.width, 1), std::max(view.height, 1));
    const Vec3 lightDir = Vec3(-0.35f, -1.0f, -0.45f).Normalized();

    Mat44 lightViewProj = Mat44::sIdentity();
    if (settings.shadows) {
        float r = settings.shadowRadius;
        Mat44 lightView = Mat44::sLookAt(settings.shadowFocus - lightDir * 30.0f, settings.shadowFocus,
                                         Vec3::sAxisZ());
        lightViewProj = orthoGL(-r, r, -r, r, 1.0f, 60.0f) * lightView;
        glBindFramebuffer(GL_FRAMEBUFFER, mShadowFbo);
        glViewport(0, 0, kShadowSize, kShadowSize);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.5f, 2.0f);
        glDisable(GL_CULL_FACE);
        glUseProgram(mDepthProgram);
        setMat(mDepthProgram, "uLightViewProj", lightViewProj);
        for (const auto *items : {&list.opaque, &list.translucent}) {
            for (const DrawItem &d : *items) {
                setMat(mDepthProgram, "uModel", d.model);
                drawItem(d);
            }
        }
        glDisable(GL_POLYGON_OFFSET_FILL);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, mMsFbo);
    glViewport(0, 0, mWidth, mHeight);
    glEnable(GL_MULTISAMPLE);
    glClearColor(settings.background.GetX(), settings.background.GetY(), settings.background.GetZ(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    Mat44 viewProj = view.proj * view.view;
    glUseProgram(mMeshProgram);
    setMat(mMeshProgram, "uViewProj", viewProj);
    setMat(mMeshProgram, "uLightViewProj", lightViewProj);
    setVec3(mMeshProgram, "uLightDir", lightDir);
    setVec3(mMeshProgram, "uEye", view.eye);
    setVec3(mMeshProgram, "uFog", settings.background);
    glUniform1i(glGetUniformLocation(mMeshProgram, "uShadows"), settings.shadows ? 1 : 0);
    glUniform1f(glGetUniformLocation(mMeshProgram, "uTexel"), 1.0f / float(kShadowSize));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, mShadowTex);
    glUniform1i(glGetUniformLocation(mMeshProgram, "uShadowMap"), 0);
    glUniform1i(glGetUniformLocation(mMeshProgram, "uTex"), 1);
    GLint texturedLoc = glGetUniformLocation(mMeshProgram, "uTextured");
    GLint cutoffLoc = glGetUniformLocation(mMeshProgram, "uCutoff");
    auto drawLit = [&](const DrawItem &d) {
        setMat(mMeshProgram, "uModel", d.model);
        setVec4(mMeshProgram, "uColour", d.colour);
        glUniform1i(texturedLoc, d.texture ? 1 : 0);
        glUniform1f(cutoffLoc, d.cutoff);
        if (d.texture) {
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, d.texture);
            glActiveTexture(GL_TEXTURE0);
        }
        drawItem(d);
    };
    glUniform1i(texturedLoc, 0);
    GLint groundLoc = glGetUniformLocation(mMeshProgram, "uGround");

    if (settings.grid) {
        glUniform1i(groundLoc, 1);
        setMat(mMeshProgram, "uModel", Mat44::sIdentity());
        setVec4(mMeshProgram, "uColour", Vec4(0.36f, 0.37f, 0.39f, 1.0f));
        mGround.draw();
    }
    glUniform1i(groundLoc, 0);
    for (const DrawItem &d : list.opaque)
        drawLit(d);
    if (!list.translucent.empty()) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        for (const DrawItem &d : list.translucent)
            drawLit(d);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }

    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    drawLines(list.lines, viewProj);
    glDisable(GL_DEPTH_TEST);
    drawLines(list.overlay, viewProj);
    glDisable(GL_BLEND);
    glBindVertexArray(0);

    glBindFramebuffer(GL_READ_FRAMEBUFFER, mMsFbo);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, mResolveFbo);
    glBlitFramebuffer(0, 0, mWidth, mHeight, 0, 0, mWidth, mHeight, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Renderer::readPixels(std::vector<uint8_t> &rgb, int &width, int &height) const
{
    width = mWidth;
    height = mHeight;
    std::vector<uint8_t> raw(size_t(width) * size_t(height) * 3);
    glBindFramebuffer(GL_FRAMEBUFFER, mResolveFbo);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, raw.data());
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    rgb.resize(raw.size());
    size_t row = size_t(width) * 3;
    for (int y = 0; y < height; ++y)
        std::copy_n(raw.data() + size_t(height - 1 - y) * row, row, rgb.data() + size_t(y) * row);
}

} // namespace rd
