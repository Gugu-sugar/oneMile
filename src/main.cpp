// T001 工程骨架：窗口 + 清屏 + 中文 ImGui + GL debug output + 临时截图。
// 命令行（临时版本，T002 会改成正式的 cli 模块）：
//   --frames N         运行 N 帧后退出
//   --screenshot PATH  在最后一帧截图（PNG）后退出；未指定 --frames 时默认 60 帧
//   --gl-selftest      故意触发一次 GL 错误，用来确认 debug 回调生效
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <stb_image_write.h>

#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#include "core/window.h"

namespace {

struct Args {
    int frames = -1;            // -1 表示一直运行
    std::string screenshot;     // 为空表示不截图
    bool glSelfTest = false;
};

Args parseArgs(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        const char* s = argv[i];
        if (!std::strcmp(s, "--frames") && i + 1 < argc) a.frames = std::atoi(argv[++i]);
        else if (!std::strcmp(s, "--screenshot") && i + 1 < argc) a.screenshot = argv[++i];
        else if (!std::strcmp(s, "--gl-selftest")) a.glSelfTest = true;
        else std::fprintf(stderr, "[WARN] 未知参数：%s\n", s);
    }
    if (!a.screenshot.empty() && a.frames < 0) a.frames = 60;
    return a;
}

// 读回默认帧缓冲（后缓冲）并存成 PNG。GL 的原点在左下，需要上下翻转。
bool saveScreenshot(const std::string& path, int w, int h) {
    std::vector<unsigned char> px(static_cast<size_t>(w) * h * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    stbi_flip_vertically_on_write(1);
    return stbi_write_png(path.c_str(), w, h, 4, px.data(), w * 4) != 0;
}

// 中文字体：运行时从系统字体目录加载（微软雅黑不可再分发，所以不放进仓库）。
// ImGui 1.92 起字形按需加载，不需要指定 glyph ranges。
void loadChineseFont(ImGuiIO& io) {
    const char* candidates[] = {"C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/NotoSansSC-VF.ttf",
                                "C:/Windows/Fonts/simhei.ttf"};
    for (const char* path : candidates) {
        if (std::filesystem::exists(path) && io.Fonts->AddFontFromFileTTF(path, 18.0f)) {
            std::fprintf(stderr, "[INFO] 字体：%s\n", path);
            return;
        }
    }
    std::fprintf(stderr, "[WARN] 没找到中文字体，使用 ImGui 默认字体（中文会显示为方块）\n");
    io.Fonts->AddFontDefault();
}

}  // namespace

int main(int argc, char** argv) {
    const Args args = parseArgs(argc, argv);
    try {
        core::Window window({});

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.IniFilename = nullptr;  // 不在工作目录生成 imgui.ini
        loadChineseFont(io);
        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(window.handle(), true);
        ImGui_ImplOpenGL3_Init("#version 450 core");

        if (args.glSelfTest) {
            std::fprintf(stderr, "[INFO] gl-selftest：下面应出现一条 [GL ERROR]\n");
            glBindTexture(GL_TEXTURE_2D, 0xDEAD);  // 未生成的纹理名 → GL_INVALID_OPERATION
        }
        const int selfTestErrors = core::Window::glErrorCount();

        for (int frame = 0; !window.shouldClose(); ++frame) {
            window.pollEvents();
            int fbw = 0, fbh = 0;
            window.framebufferSize(fbw, fbh);

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();

            ImGui::SetNextWindowPos(ImVec2(20, 20), ImGuiCond_Once);
            ImGui::Begin("送外卖模拟器 · T001");
            ImGui::Text("工程骨架运行中：汤不能洒！");
            ImGui::Separator();
            ImGui::Text("GL：%s", reinterpret_cast<const char*>(glGetString(GL_VERSION)));
            ImGui::Text("显卡：%s", reinterpret_cast<const char*>(glGetString(GL_RENDERER)));
            ImGui::Text("帧缓冲：%d × %d", fbw, fbh);
            ImGui::Text("帧率：%.1f FPS", io.Framerate);
            ImGui::Text("GL 错误数：%d", core::Window::glErrorCount() - selfTestErrors);
            ImGui::End();
            ImGui::Render();

            glViewport(0, 0, fbw, fbh);
            glClearColor(0.53f, 0.72f, 0.90f, 1.0f);  // 白天的天空蓝
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

            const bool lastFrame = (args.frames >= 0 && frame + 1 >= args.frames);
            if (lastFrame && !args.screenshot.empty()) {
                const bool ok = saveScreenshot(args.screenshot, fbw, fbh);
                std::fprintf(stderr, "[INFO] 截图%s：%s\n", ok ? "已保存" : "失败", args.screenshot.c_str());
            }
            window.swapBuffers();
            if (lastFrame) window.requestClose();
        }

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();

        const int unexpected = core::Window::glErrorCount() - selfTestErrors;
        std::fprintf(stderr, "[INFO] 退出。意外 GL 错误：%d\n", unexpected);
        return unexpected > 0 ? 2 : 0;  // 非零返回码供自测脚本判断
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[FATAL] %s\n", e.what());
        return 1;
    }
}
