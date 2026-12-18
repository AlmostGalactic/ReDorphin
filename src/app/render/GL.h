#pragma once

#include <cstddef>
#include <cstdint>

// The subset of OpenGL 3.3 core the renderer uses, loaded at runtime through GLFW so no system
// GL headers or extension loader are needed.

using GLenum = unsigned int;
using GLuint = unsigned int;
using GLint = int;
using GLsizei = int;
using GLboolean = unsigned char;
using GLbitfield = unsigned int;
using GLfloat = float;
using GLchar = char;
using GLsizeiptr = std::ptrdiff_t;
using GLintptr = std::ptrdiff_t;

#ifdef _WIN32
#define RD_GLAPI __stdcall
#else
#define RD_GLAPI
#endif

#define RD_GL_FUNCTIONS(X)                                                                                         \
    X(void, Viewport, GLint, GLint, GLsizei, GLsizei)                                                              \
    X(void, Clear, GLbitfield)                                                                                     \
    X(void, ClearColor, GLfloat, GLfloat, GLfloat, GLfloat)                                                        \
    X(void, Enable, GLenum)                                                                                        \
    X(void, Disable, GLenum)                                                                                       \
    X(void, CullFace, GLenum)                                                                                      \
    X(void, DepthFunc, GLenum)                                                                                     \
    X(void, DepthMask, GLboolean)                                                                                  \
    X(void, BlendFunc, GLenum, GLenum)                                                                             \
    X(void, PolygonOffset, GLfloat, GLfloat)                                                                       \
    X(void, PixelStorei, GLenum, GLint)                                                                            \
    X(void, ReadPixels, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void *)                                    \
    X(void, DrawArrays, GLenum, GLint, GLsizei)                                                                    \
    X(void, DrawElements, GLenum, GLsizei, GLenum, const void *)                                                   \
    X(void, GenTextures, GLsizei, GLuint *)                                                                        \
    X(void, DeleteTextures, GLsizei, const GLuint *)                                                               \
    X(void, BindTexture, GLenum, GLuint)                                                                           \
    X(void, TexImage2D, GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void *)               \
    X(void, TexParameteri, GLenum, GLenum, GLint)                                                                  \
    X(void, TexParameterfv, GLenum, GLenum, const GLfloat *)                                                       \
    X(void, ActiveTexture, GLenum)                                                                                 \
    X(void, GenerateMipmap, GLenum)                                                                                \
    X(GLuint, CreateShader, GLenum)                                                                                \
    X(void, ShaderSource, GLuint, GLsizei, const GLchar *const *, const GLint *)                                   \
    X(void, CompileShader, GLuint)                                                                                 \
    X(void, GetShaderiv, GLuint, GLenum, GLint *)                                                                  \
    X(void, GetShaderInfoLog, GLuint, GLsizei, GLsizei *, GLchar *)                                                \
    X(void, DeleteShader, GLuint)                                                                                  \
    X(GLuint, CreateProgram)                                                                                       \
    X(void, AttachShader, GLuint, GLuint)                                                                          \
    X(void, LinkProgram, GLuint)                                                                                   \
    X(void, GetProgramiv, GLuint, GLenum, GLint *)                                                                 \
    X(void, GetProgramInfoLog, GLuint, GLsizei, GLsizei *, GLchar *)                                               \
    X(void, DeleteProgram, GLuint)                                                                                 \
    X(void, UseProgram, GLuint)                                                                                    \
    X(GLint, GetUniformLocation, GLuint, const GLchar *)                                                           \
    X(void, Uniform1i, GLint, GLint)                                                                               \
    X(void, Uniform1f, GLint, GLfloat)                                                                             \
    X(void, Uniform3fv, GLint, GLsizei, const GLfloat *)                                                           \
    X(void, Uniform4fv, GLint, GLsizei, const GLfloat *)                                                           \
    X(void, UniformMatrix4fv, GLint, GLsizei, GLboolean, const GLfloat *)                                          \
    X(void, GenVertexArrays, GLsizei, GLuint *)                                                                    \
    X(void, DeleteVertexArrays, GLsizei, const GLuint *)                                                           \
    X(void, BindVertexArray, GLuint)                                                                               \
    X(void, GenBuffers, GLsizei, GLuint *)                                                                         \
    X(void, DeleteBuffers, GLsizei, const GLuint *)                                                                \
    X(void, BindBuffer, GLenum, GLuint)                                                                            \
    X(void, BufferData, GLenum, GLsizeiptr, const void *, GLenum)                                                  \
    X(void, EnableVertexAttribArray, GLuint)                                                                       \
    X(void, VertexAttribPointer, GLuint, GLint, GLenum, GLboolean, GLsizei, const void *)                          \
    X(void, GenFramebuffers, GLsizei, GLuint *)                                                                    \
    X(void, DeleteFramebuffers, GLsizei, const GLuint *)                                                           \
    X(void, BindFramebuffer, GLenum, GLuint)                                                                       \
    X(void, FramebufferTexture2D, GLenum, GLenum, GLenum, GLuint, GLint)                                           \
    X(GLenum, CheckFramebufferStatus, GLenum)                                                                      \
    X(void, GenRenderbuffers, GLsizei, GLuint *)                                                                   \
    X(void, DeleteRenderbuffers, GLsizei, const GLuint *)                                                          \
    X(void, BindRenderbuffer, GLenum, GLuint)                                                                      \
    X(void, RenderbufferStorageMultisample, GLenum, GLsizei, GLenum, GLsizei, GLsizei)                             \
    X(void, FramebufferRenderbuffer, GLenum, GLenum, GLenum, GLuint)                                               \
    X(void, BlitFramebuffer, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum)           \
    X(void, DrawBuffer, GLenum)                                                                                    \
    X(void, ReadBuffer, GLenum)

#define RD_GL_DECLARE(ret, name, ...)                                                                              \
    using PFN_gl##name = ret(RD_GLAPI *)(__VA_ARGS__);                                                             \
    extern PFN_gl##name gl##name;
RD_GL_FUNCTIONS(RD_GL_DECLARE)
#undef RD_GL_DECLARE

namespace gl {

// Loads every function above from the current context. Returns the name of the first one that
// is missing, or nullptr on success.
const char *load();

} // namespace gl

constexpr GLenum GL_FALSE = 0;
constexpr GLenum GL_TRUE = 1;
constexpr GLenum GL_TRIANGLES = 0x0004;
constexpr GLenum GL_LINES = 0x0001;
constexpr GLenum GL_UNSIGNED_BYTE = 0x1401;
constexpr GLenum GL_UNSIGNED_INT = 0x1405;
constexpr GLenum GL_FLOAT = 0x1406;
constexpr GLenum GL_DEPTH_BUFFER_BIT = 0x00000100;
constexpr GLenum GL_COLOR_BUFFER_BIT = 0x00004000;
constexpr GLenum GL_DEPTH_TEST = 0x0B71;
constexpr GLenum GL_CULL_FACE = 0x0B44;
constexpr GLenum GL_BLEND = 0x0BE2;
constexpr GLenum GL_POLYGON_OFFSET_FILL = 0x8037;
constexpr GLenum GL_MULTISAMPLE = 0x809D;
constexpr GLenum GL_BACK = 0x0405;
constexpr GLenum GL_FRONT = 0x0404;
constexpr GLenum GL_NONE = 0;
constexpr GLenum GL_LEQUAL = 0x0203;
constexpr GLenum GL_LESS = 0x0201;
constexpr GLenum GL_SRC_ALPHA = 0x0302;
constexpr GLenum GL_ONE_MINUS_SRC_ALPHA = 0x0303;
constexpr GLenum GL_PACK_ALIGNMENT = 0x0D05;
constexpr GLenum GL_RGB = 0x1907;
constexpr GLenum GL_RGBA = 0x1908;
constexpr GLenum GL_RGBA8 = 0x8058;
constexpr GLenum GL_DEPTH_COMPONENT = 0x1902;
constexpr GLenum GL_DEPTH_COMPONENT24 = 0x81A6;
constexpr GLenum GL_DEPTH24_STENCIL8 = 0x88F0;
constexpr GLenum GL_TEXTURE_2D = 0x0DE1;
constexpr GLenum GL_TEXTURE0 = 0x84C0;
constexpr GLenum GL_TEXTURE1 = 0x84C1;
constexpr GLenum GL_REPEAT = 0x2901;
constexpr GLenum GL_LINEAR_MIPMAP_LINEAR = 0x2703;
constexpr GLenum GL_SRGB8_ALPHA8 = 0x8C43;
constexpr GLenum GL_UNPACK_ALIGNMENT = 0x0CF5;
constexpr GLenum GL_TEXTURE_MIN_FILTER = 0x2801;
constexpr GLenum GL_TEXTURE_MAG_FILTER = 0x2800;
constexpr GLenum GL_TEXTURE_WRAP_S = 0x2802;
constexpr GLenum GL_TEXTURE_WRAP_T = 0x2803;
constexpr GLenum GL_TEXTURE_BORDER_COLOR = 0x1004;
constexpr GLenum GL_TEXTURE_COMPARE_MODE = 0x884C;
constexpr GLenum GL_TEXTURE_COMPARE_FUNC = 0x884D;
constexpr GLenum GL_COMPARE_REF_TO_TEXTURE = 0x884E;
constexpr GLenum GL_LINEAR = 0x2601;
constexpr GLenum GL_NEAREST = 0x2600;
constexpr GLenum GL_CLAMP_TO_EDGE = 0x812F;
constexpr GLenum GL_CLAMP_TO_BORDER = 0x812D;
constexpr GLenum GL_VERTEX_SHADER = 0x8B31;
constexpr GLenum GL_FRAGMENT_SHADER = 0x8B30;
constexpr GLenum GL_COMPILE_STATUS = 0x8B81;
constexpr GLenum GL_LINK_STATUS = 0x8B82;
constexpr GLenum GL_ARRAY_BUFFER = 0x8892;
constexpr GLenum GL_ELEMENT_ARRAY_BUFFER = 0x8893;
constexpr GLenum GL_STATIC_DRAW = 0x88E4;
constexpr GLenum GL_DYNAMIC_DRAW = 0x88E8;
constexpr GLenum GL_FRAMEBUFFER = 0x8D40;
constexpr GLenum GL_READ_FRAMEBUFFER = 0x8CA8;
constexpr GLenum GL_DRAW_FRAMEBUFFER = 0x8CA9;
constexpr GLenum GL_RENDERBUFFER = 0x8D41;
constexpr GLenum GL_COLOR_ATTACHMENT0 = 0x8CE0;
constexpr GLenum GL_DEPTH_ATTACHMENT = 0x8D00;
constexpr GLenum GL_DEPTH_STENCIL_ATTACHMENT = 0x821A;
constexpr GLenum GL_FRAMEBUFFER_COMPLETE = 0x8CD5;
