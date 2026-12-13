#include "core/app.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#ifdef _WIN32
#include <windows.h>
#include <imm.h>
#include <timeapi.h>
#endif

#include <cstdio>
#include <filesystem>
#include <string>

#include "core/fixed_step.h"
#include "core/input.h"
#include "core/metrics.h"
#include "core/replay.h"
#include "core/scene.h"
#include "core/screenshot.h"
#include "core/window.h"
#include "core/paths.h"
#include "core/tuning.h"
#include "gfx/shader.h"
#include "ui/debug_panels.h"

namespace core {
namespace {

// 中文字体：运行时从系统字体目录加载（微软雅黑不可再分发，D007）
void loadChineseFont(ImGuiIO& io) {
    const char* candidates[] = {"C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/NotoSansSC-VF.ttf",
                                "C:/Windows/Fonts/simhei.ttf"};
    for (const char* path : candidates) {
        if (std::filesystem::exists(path) && io.Fonts->AddFontFromFileTTF(path, 18.0f)) {
            std::fprintf(stderr, "[INFO] 字体：%s\n", path);
            return;
        }
    }
    std::fprintf(stderr, "[WARN] 没找到中文字体，使用 ImGui 默认字体\n");
    io.Fonts->AddFontDefault();
}

// 把这一帧的时长补到 1/fpsCap 秒。Windows 默认 Sleep 精度约 15 ms，
// 所以先 timeBeginPeriod(1)，再用「粗睡 + 最后 1 ms 忙等」凑准。
void waitForFrameCap(double frameStart, int fpsCap) {
    if (fpsCap <= 0) return;
    const double target = frameStart + 1.0 / fpsCap;
    for (;;) {
        const double remain = target - glfwGetTime();
        if (remain <= 0) break;
#ifdef _WIN32
        if (remain > 0.002) Sleep(1);
#endif
    }
}

}  // namespace

int runApp(const CliArgs& args) {
    const std::string root = args.root.empty() ? std::string(PROJECT_ROOT) : args.root;
    std::fprintf(stderr, "[INFO] 项目根目录：%s\n", root.c_str());
    setProjectRoot(root);

    // 先加载参数表，再创建场景：场景构造时用 def() 登记参数，值以文件为准
    Tuning& tuning = Tuning::instance();
    tuning.open(projectPath("config/tuning.json"));
    for (const auto& [key, value] : args.sets) {  // --set：在场景构造之前生效，构造函数里读到的就是覆盖值
        tuning.setOverride(key, value);
        std::fprintf(stderr, "[INFO] --set %s = %g（只在本次运行生效，不写回文件）\n", key.c_str(), value);
    }

    // ---- 回放文件先读：场景构造时就要用文件头里的种子（T010） ----
    ReplayReader replay;
    const bool replaying = !args.replay.empty();
    if (replaying) {
        std::string err;
        if (!replay.loadFile(args.replay, err)) {
            std::fprintf(stderr, "[FATAL] 回放文件 %s：%s\n", args.replay.c_str(), err.c_str());
            return 1;
        }
    }
    // 种子：回放时以文件头为准（没写 seed 的旧回放就是默认种子），否则用 --seed
    SceneConfig sceneCfg;
    sceneCfg.seed = replaying ? replay.header().seed : args.seed;
    if (replaying && args.seedGiven && args.seed != replay.header().seed)
        std::fprintf(stderr, "[WARN] 回放文件头的种子是 %llu，忽略 --seed %llu\n",
                     static_cast<unsigned long long>(replay.header().seed), args.seed);

    registerAllScenes();
    auto scene = createScene(args.scene, sceneCfg);
    if (!scene) {
        std::fprintf(stderr, "[FATAL] 未知场景 \"%s\"。可用：", args.scene.c_str());
        for (const auto& n : sceneNames()) std::fprintf(stderr, "%s ", n.c_str());
        std::fprintf(stderr, "\n");
        return 1;
    }
    tuning.saveIfNewEntries();  // 文件里还没有的新参数补写进去，让 json 总是列全
    for (const auto& [key, value] : args.sets)
        if (!tuning.entries().count(key))
            std::fprintf(stderr, "[WARN] --set %s：这个场景没有登记这个参数（拼错了？），覆盖不起作用\n",
                         key.c_str());
    const std::string tuningHash = tuning.hash();
    std::fprintf(stderr, "[INFO] tuning 哈希 %s   种子 %llu\n", tuningHash.c_str(),
                 static_cast<unsigned long long>(sceneCfg.seed));

    // ---- 回放 / 录制 / 日志 ----
    if (replaying) {
        if (!replay.header().scene.empty() && replay.header().scene != args.scene)
            std::fprintf(stderr, "[WARN] 回放录自场景 %s，当前场景是 %s\n", replay.header().scene.c_str(),
                         args.scene.c_str());
        std::fprintf(stderr, "[INFO] 回放 %s：%zu 个事件，结束步 %lld\n", args.replay.c_str(), replay.eventCount(),
                     replay.endStep());
        if (!replay.header().tuningHash.empty() && replay.header().tuningHash != tuningHash)
            std::fprintf(stderr, "[WARN] 回放录制时的参数（哈希 %s）和现在（%s）不同，结果可能和录制时不一样\n",
                         replay.header().tuningHash.c_str(), tuningHash.c_str());
    }
    ReplayRecorder recorder;
    if (!args.record.empty()) {
        if (!recorder.open(args.record, ReplayHeader{1, args.scene, tuningHash, sceneCfg.seed})) {
            std::fprintf(stderr, "[FATAL] 无法写入录制文件 %s\n", args.record.c_str());
            return 1;
        }
        std::fprintf(stderr, "[INFO] 录制输入到 %s\n", args.record.c_str());
    }
    Metrics metrics;
    if (!args.log.empty() && !metrics.open(args.log)) {
        std::fprintf(stderr, "[FATAL] 无法写入日志 %s\n", args.log.c_str());
        return 1;
    }
    scene->registerMetrics(metrics);

    // ---- 窗口与 ImGui ----
    WindowDesc wd;
    wd.visible = !args.hidden;
    wd.vsync = !(args.fpsCap > 0 || args.fast || args.hidden);  // 这些模式下不让显示器刷新率卡住帧率
    Window window(wd);
#ifdef _WIN32
    timeBeginPeriod(1);
#endif

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    loadChineseFont(io);
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window.handle(), true);
    ImGui_ImplOpenGL3_Init("#version 450 core");
#ifdef _WIN32
    // 试玩的同学多半开着中文输入法：不关的话按 WASD 会弹出候选框
    if (args.playtest) ImmAssociateContextEx(static_cast<HWND>(ImGui::GetMainViewport()->PlatformHandleRaw), nullptr, 0);
#endif

    if (args.glSelfTest) {
        std::fprintf(stderr, "[INFO] gl-selftest：下面应出现一条 [GL ERROR]\n");
        glBindTexture(GL_TEXTURE_2D, 0xDEAD);
    }
    const int selfTestErrors = Window::glErrorCount();

    // ---- 帧循环 ----
    FixedStepClock clock;
    InputTracker tracker;
    long long step = 0;
    int frame = 0;
    bool finished = false;
    bool showTuning = args.framing;
    double lastTime = glfwGetTime();

    while (!finished && !window.shouldClose()) {
        const double frameStart = glfwGetTime();
        const double realDt = frameStart - lastTime;
        lastTime = frameStart;

        window.pollEvents();
        const KeyBits liveDown = pollKeyboard(window.handle());
        // 热重载：着色器和 tuning.json 被修改后自动生效（内部每 0.5 秒检查一次）
        gfx::Shader::pollAll(frameStart);
        tuning.pollReload(frameStart);

        // 1) 物理：本帧该走几步就走几步，每步 dt 固定
        const int n = args.fast ? kFastStepsPerFrame : clock.advance(realDt);
        for (int i = 0; i < n; ++i) {
            if ((args.steps >= 0 && step >= args.steps) || (replaying && replay.endStep() >= 0 && step >= replay.endStep())) {
                finished = true;
                break;
            }
            const KeyBits down = replaying ? replay.downAt(step) : static_cast<KeyBits>(liveDown | scene->takeUiKeys());
            const InputState input = tracker.next(down);
            recorder.record(step, down);
            scene->fixedUpdate(input, kPhysicsDt);
            ++step;
            scene->writeMetrics(metrics);
            metrics.writeRow(step, step * kPhysicsDt);
        }
        if (args.steps >= 0 && step >= args.steps) finished = true;
        if (replaying && replay.endStep() >= 0 && step >= replay.endStep()) finished = true;

        // 2) 渲染：在上一步和当前步之间插值
        const double alpha = (args.fast || finished) ? 1.0 : clock.alpha();
        int fbw = 0, fbh = 0;
        window.framebufferSize(fbw, fbh);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        glViewport(0, 0, fbw, fbh);
        glClearColor(0.18f, 0.20f, 0.24f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        scene->render(RenderContext{fbw, fbh}, alpha);

        // 试玩模式不显示调试面板，也不能打开调参面板：同学改了数值，成绩就没法比了
        if (!args.playtest) {
            if (ImGui::IsKeyPressed(ImGuiKey_F1, false)) showTuning = !showTuning;
            const auto* layout = fbw > 0 && fbh > 0 ? scene->rideLayout() : nullptr;
            ui::drawTuningPanel(&showTuning, replaying || recorder.isOpen(), layout);
            // 构图时不让运行日志挡住车道。--framing 下 F1 可在调节面板和干净预览之间切换。
            if (!args.framing && !(showTuning && layout)) {
                ImGui::SetNextWindowPos(ImVec2(12, 12), ImGuiCond_Once);
                ImGui::SetNextWindowBgAlpha(0.75f);
                ImGui::Begin("运行状态", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
                ImGui::Text("场景 %s   帧 %d   物理步 %lld", args.scene.c_str(), frame, step);
                ImGui::Text("帧率 %.0f FPS   本帧步数 %d   插值 α=%.2f", io.Framerate, n, alpha);
                ImGui::Text("按键 %s", formatKeys(replaying ? replay.downAt(step > 0 ? step - 1 : 0) : liveDown).c_str());
                if (replaying) ImGui::TextColored(ImVec4(0.4f, 0.9f, 1, 1), "回放中：%s", args.replay.c_str());
                if (recorder.isOpen()) ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "● 录制中：%s", args.record.c_str());
                if (clock.droppedTime() > 0) ImGui::Text("卡顿丢弃 %.2f s", clock.droppedTime());
                if (gfx::Shader::compileErrorCount() > 0)
                    ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "着色器编译失败 %d 次（详见控制台）", gfx::Shader::compileErrorCount());
                scene->debugUI();
                ImGui::End();
            }
        }

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        ++frame;
        if (args.frames >= 0 && frame >= args.frames) finished = true;
        if (finished && !args.screenshot.empty()) {
            const bool ok = saveScreenshotPng(args.screenshot, fbw, fbh);
            std::fprintf(stderr, "[INFO] 截图%s：%s（%d×%d）%s\n", ok ? "已保存" : "失败", args.screenshot.c_str(), fbw,
                         fbh, lastScreenshotHadContent() ? "" : " [WARN] 画面是纯色，可能没读到内容");
        }
        window.swapBuffers();
        waitForFrameCap(frameStart, args.fpsCap);
    }

    recorder.close(step);
    metrics.close();
    scene.reset();  // 场景持有 GL 资源（着色器、VAO），必须在窗口（GL 上下文）销毁之前释放
#ifdef _WIN32
    timeEndPeriod(1);
#endif
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    const int unexpected = Window::glErrorCount() - selfTestErrors;
    std::fprintf(stderr, "[INFO] 退出：%d 帧，%lld 物理步，意外 GL 错误 %d\n", frame, step, unexpected);
    return unexpected > 0 ? 2 : 0;
}

}  // namespace core
