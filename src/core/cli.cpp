#include "core/cli.h"

#include <charconv>
#include <cstring>

namespace core {
namespace {

template <class T>
bool parseNumber(const char* s, T& out) {
    const char* end = s + std::strlen(s);
    auto [p, ec] = std::from_chars(s, end, out);
    return ec == std::errc() && p == end;
}

}  // namespace

bool parseCli(int argc, const char* const* argv, CliArgs& a, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string opt = argv[i];
        // 需要一个值的参数
        auto value = [&](const char*& v) -> bool {
            if (i + 1 >= argc) {
                err = opt + " 需要一个值";
                return false;
            }
            v = argv[++i];
            return true;
        };
        const char* v = nullptr;
        if (opt == "--scene") { if (!value(v)) return false; a.scene = v; }
        else if (opt == "--steps") {
            if (!value(v) || !parseNumber(v, a.steps) || a.steps < 0) { err = "--steps 需要非负整数"; return false; }
        } else if (opt == "--frames") {
            if (!value(v) || !parseNumber(v, a.frames) || a.frames < 0) { err = "--frames 需要非负整数"; return false; }
        } else if (opt == "--fps-cap") {
            if (!value(v) || !parseNumber(v, a.fpsCap) || a.fpsCap <= 0) { err = "--fps-cap 需要正整数"; return false; }
        }
        else if (opt == "--seed") {
            if (!value(v) || !parseNumber(v, a.seed)) { err = "--seed 需要非负整数"; return false; }
            a.seedGiven = true;
        }
        else if (opt == "--set") {
            if (!value(v)) return false;
            const std::string kv = v;
            const auto eq = kv.find('=');
            const auto dot = kv.find('.');
            double num = 0;
            // 键必须是「组.名」：点在等号前，且点的两边都不空
            if (eq == std::string::npos || dot == std::string::npos || dot == 0 || dot + 1 >= eq ||
                !parseNumber(kv.c_str() + eq + 1, num)) {
                err = "--set 需要 组.名=数值，比如 --set cars.enabled=0（收到：" + kv + "）";
                return false;
            }
            a.sets.emplace_back(kv.substr(0, eq), num);
        }
        else if (opt == "--screenshot") { if (!value(v)) return false; a.screenshot = v; }
        else if (opt == "--log") { if (!value(v)) return false; a.log = v; }
        else if (opt == "--record") { if (!value(v)) return false; a.record = v; }
        else if (opt == "--replay") { if (!value(v)) return false; a.replay = v; }
        else if (opt == "--root") { if (!value(v)) return false; a.root = v; }
        else if (opt == "--hidden") a.hidden = true;
        else if (opt == "--framing") a.framing = true;
        else if (opt == "--fast") a.fast = true;
        else if (opt == "--gl-selftest") a.glSelfTest = true;
        else if (opt == "--playtest") a.playtest = true;
        else if (opt == "--help" || opt == "-h") a.help = true;
        else {
            err = "未知参数：" + opt;
            return false;
        }
    }
    // 只给了 --screenshot、没有任何结束条件时，默认跑 60 帧
    if (!a.screenshot.empty() && a.frames < 0 && a.steps < 0 && a.replay.empty()) a.frames = 60;
    return true;
}

void applyPlaytestDefaults(CliArgs& a, const std::string& timestamp) {
    if (a.scene == CliArgs{}.scene) a.scene = "playtest";
    if (a.replay.empty() && a.record.empty()) a.record = "out/playtest_" + timestamp + ".txt";
}

const char* cliUsage() {
    return "用法：delivery [选项]\n"
           "  --scene <名>        场景（默认 sandbox）\n"
           "  --steps N           跑满 N 个物理步后退出（确定性对比用）\n"
           "  --frames N          跑满 N 个渲染帧后退出\n"
           "  --screenshot <png>  退出前截图（只给它时默认 60 帧）\n"
           "  --log <csv>         每个物理步写一行 CSV\n"
           "  --seed N            随机种子（默认 1；城市布局由它决定，回放时以文件头为准）\n"
           "  --set 组.名=值      临时覆盖一个 tuning 参数（可多次，不写回文件），如 --set cars.enabled=0\n"
           "  --record <txt>      录制输入\n"
           "  --replay <txt>      回放输入（回放到 END 后自动退出）\n"
           "  --framing           直接打开 F1 构图面板，隐藏运行状态（配合 --scene city 或 delivery）\n"
           "  --hidden            不显示窗口\n"
           "  --fps-cap N         限制渲染帧率（会关闭 vsync）\n"
           "  --fast              不看真实时间，尽快跑完（无头测试用）\n"
           "  --root <dir>        项目根目录\n"
           "  --playtest          试玩模式：进试玩场景、自动录制到 out/、隐藏调试界面\n"
           "  --gl-selftest       故意触发一次 GL 错误\n";
}

}  // namespace core
