// 入口：解析命令行，交给 core::runApp。参数说明见 core/cli.cpp 或运行 --help。
#include <chrono>
#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <string>

#ifdef DELIVERY_PACK
#include <windows.h>
#endif

#include "core/app.h"
#include "core/cli.h"

namespace {

// 录制文件名用的本地时间，例如 20261118_153012
std::string timestampNow() {
    const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm local{};
    localtime_s(&local, &now);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &local);
    return buf;
}

#ifdef DELIVERY_PACK
// 试玩包没有控制台，出错时只能弹窗告诉同学
void showPackError(const wchar_t* message) { MessageBoxW(nullptr, message, L"送外卖模拟器", MB_OK | MB_ICONERROR); }

// 试玩包的运行环境：以 exe 所在目录为根，日志写到 out/last_run.log。
// 切换当前目录后内部一律用相对路径，同学解压到中文目录也不受影响。
bool preparePackEnvironment(core::CliArgs& args) {
    wchar_t exePath[MAX_PATH];
    const DWORD len = GetModuleFileNameW(nullptr, exePath, MAX_PATH);
    std::error_code ec;
    if (len > 0 && len < MAX_PATH) std::filesystem::current_path(std::filesystem::path(exePath).parent_path(), ec);
    if (args.root.empty()) args.root = ".";

    std::filesystem::create_directories("out", ec);
    FILE* ignored = nullptr;
    freopen_s(&ignored, "out/last_run.log", "w", stderr);

    if (!std::filesystem::exists("shaders/lambert.vert", ec) || !std::filesystem::exists("config/tuning.json", ec)) {
        std::fprintf(stderr, "[FATAL] 找不到 shaders/ 或 config/，可能没有解压\n");
        showPackError(L"找不到游戏文件。请先把压缩包完整解压，再运行 delivery.exe。");
        return false;
    }
    return true;
}
#endif

}  // namespace

int main(int argc, char** argv) {
    core::CliArgs args;
#ifdef DELIVERY_PACK
    args.playtest = true;  // 试玩包双击即进入试玩
#elif defined(NDEBUG)
    // 开发版 Release 双击直接试玩样板所在城市。带参数的回放和测试保持原入口。
    if (argc == 1) {
        args.playtest = true;
        args.scene = "delivery";
        args.seed = 5;
    }
#endif
    std::string err;
    if (!core::parseCli(argc, argv, args, err)) {
        std::fprintf(stderr, "[FATAL] %s\n%s", err.c_str(), core::cliUsage());
        return 1;
    }
    if (args.help) {
        std::fprintf(stdout, "%s", core::cliUsage());
        return 0;
    }
#ifdef DELIVERY_PACK
    if (!preparePackEnvironment(args)) return 1;
#endif
    if (args.playtest) core::applyPlaytestDefaults(args, timestampNow());

    int code = 1;
    try {
        code = core::runApp(args);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[FATAL] %s\n", e.what());
    }
#ifdef DELIVERY_PACK
    if (code == 1) showPackError(L"启动失败，可能是显卡驱动不支持 OpenGL 4.5。\n请把 out 文件夹里的 last_run.log 发给作者。");
#endif
    return code;
}
