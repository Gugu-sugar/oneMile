#include "core/window.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <atomic>
#include <cstdio>
#include <stdexcept>

namespace core {
namespace {

std::atomic<int> g_glErrors{0};

const char* severityName(GLenum s) {
    switch (s) {
        case GL_DEBUG_SEVERITY_HIGH: return "HIGH";
        case GL_DEBUG_SEVERITY_MEDIUM: return "MEDIUM";
        case GL_DEBUG_SEVERITY_LOW: return "LOW";
        default: return "NOTE";
    }
}

void APIENTRY glDebugCallback(GLenum source, GLenum type, GLuint id, GLenum severity, GLsizei,
                              const GLchar* message, const void*) {
    (void)source;
    if (severity == GL_DEBUG_SEVERITY_NOTIFICATION) return;  // 驱动的提示信息太多，过滤掉
    const bool isError = (type == GL_DEBUG_TYPE_ERROR);
    if (isError) ++g_glErrors;
    // 统一前缀，方便自测时 grep：[GL ERROR] / [GL WARN]
    std::fprintf(stderr, "[GL %s] (%s, id=%u) %s\n", isError ? "ERROR" : "WARN",
                 severityName(severity), id, message);
}

void glfwErrorCallback(int code, const char* desc) {
    std::fprintf(stderr, "[GLFW ERROR] %d: %s\n", code, desc);
}

}  // namespace

Window::Window(const WindowDesc& desc) {
    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit()) throw std::runtime_error("glfwInit 失败");

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 5);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_OPENGL_DEBUG_CONTEXT, desc.glDebug ? GLFW_TRUE : GLFW_FALSE);
    glfwWindowHint(GLFW_SRGB_CAPABLE, GLFW_TRUE);
    glfwWindowHint(GLFW_VISIBLE, desc.visible ? GLFW_TRUE : GLFW_FALSE);

    m_window = glfwCreateWindow(desc.width, desc.height, desc.title.c_str(), nullptr, nullptr);
    if (!m_window) {
        glfwTerminate();
        throw std::runtime_error("创建窗口失败：显卡驱动可能不支持 OpenGL 4.5 Core");
    }
    glfwMakeContextCurrent(m_window);
    glfwSwapInterval(desc.vsync ? 1 : 0);

    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress))) {
        throw std::runtime_error("gladLoadGL 失败");
    }

    std::fprintf(stderr, "[INFO] GL %s | %s | %s\n",
                 reinterpret_cast<const char*>(glGetString(GL_VERSION)),
                 reinterpret_cast<const char*>(glGetString(GL_RENDERER)),
                 reinterpret_cast<const char*>(glGetString(GL_VENDOR)));

    if (desc.glDebug) {
        GLint flags = 0;
        glGetIntegerv(GL_CONTEXT_FLAGS, &flags);
        if (flags & GL_CONTEXT_FLAG_DEBUG_BIT) {
            glEnable(GL_DEBUG_OUTPUT);
            glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);  // 回调发生在出错的那次调用内，便于断点
            glDebugMessageCallback(glDebugCallback, nullptr);
            std::fprintf(stderr, "[INFO] GL debug output 已启用\n");
        } else {
            std::fprintf(stderr, "[WARN] 未获得 debug context，GL 错误不会被报告\n");
        }
    }
}

Window::~Window() {
    if (m_window) glfwDestroyWindow(m_window);
    glfwTerminate();
}

bool Window::shouldClose() const { return glfwWindowShouldClose(m_window); }
void Window::requestClose() { glfwSetWindowShouldClose(m_window, GLFW_TRUE); }
void Window::pollEvents() { glfwPollEvents(); }
void Window::swapBuffers() { glfwSwapBuffers(m_window); }
void Window::framebufferSize(int& w, int& h) const { glfwGetFramebufferSize(m_window, &w, &h); }
int Window::glErrorCount() { return g_glErrors.load(); }

}  // namespace core
