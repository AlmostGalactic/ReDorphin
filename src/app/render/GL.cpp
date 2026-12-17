#include "render/GL.h"

#include <GLFW/glfw3.h>

#define RD_GL_DEFINE(ret, name, ...) PFN_gl##name gl##name = nullptr;
RD_GL_FUNCTIONS(RD_GL_DEFINE)
#undef RD_GL_DEFINE

namespace gl {

const char *load()
{
#define RD_GL_LOAD(ret, name, ...)                                                                                 \
    gl##name = reinterpret_cast<PFN_gl##name>(glfwGetProcAddress("gl" #name));                                     \
    if (!gl##name)                                                                                                 \
        return "gl" #name;
    RD_GL_FUNCTIONS(RD_GL_LOAD)
#undef RD_GL_LOAD
    return nullptr;
}

} // namespace gl
