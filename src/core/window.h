#pragma once
#include <string>

struct GLFWwindow;

namespace core {

struct WindowDesc {
    int width = 1600;
    int height = 900;
    std::string title = "送外卖模拟器";
    bool vsync = true;
    bool visible = true;   // false：不显示窗口（--hidden，无头自测）
    bool glDebug = true;   // 请求 debug context 并安装 glDebugMessageCallback
};

// GLFW 窗口 + OpenGL 4.5 Core 上下文。构造失败会抛 std::runtime_error。
class Window {
public:
    explicit Window(const WindowDesc& desc);
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    bool shouldClose() const;
    void requestClose();
    void pollEvents();
    void swapBuffers();

    // 帧缓冲尺寸（像素）。高 DPI 下可能和窗口尺寸不同，渲染一律用这个。
    void framebufferSize(int& w, int& h) const;
    GLFWwindow* handle() const { return m_window; }

    // 自检启动以来 GL debug output 报告的 error 数量
    static int glErrorCount();

private:
    GLFWwindow* m_window = nullptr;
};

}  // namespace core
