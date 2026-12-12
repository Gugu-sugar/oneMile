#pragma once
#include <string>
#include <utility>
#include <vector>

#include "core/rng.h"

namespace core {

// 命令行参数。所有自测都通过这些参数驱动，见 CLAUDE.md「常用命令」。
struct CliArgs {
    std::string scene = "sandbox";  // 场景名
    long long steps = -1;           // 跑满 N 个物理步后退出（-1 = 不限）。做确定性对比时用它
    int frames = -1;                // 跑满 N 个渲染帧后退出（-1 = 不限）
    std::string screenshot;         // 退出前最后一帧截图（PNG）
    std::string log;                // 每个物理步写一行 CSV
    std::string record;             // 录制输入到文件
    std::string replay;             // 从文件回放输入（代替键盘）
    bool hidden = false;            // 不显示窗口
    bool framing = false;           // 启动时直接进入 F1 构图面板
    int fpsCap = 0;                 // 限制渲染帧率（>0 时自动关闭 vsync）
    bool fast = false;              // 不看真实时间，每渲染帧固定推进 kFastStepsPerFrame 步
    std::string root;               // 项目根目录（默认为编译时的 PROJECT_ROOT）
    bool glSelfTest = false;        // 故意触发一次 GL 错误，验证 debug 回调
    bool playtest = false;          // 试玩模式（T009）：进试玩场景、自动录制、隐藏调试界面
    unsigned long long seed = kDefaultSeed;  // 场景 PRNG 的种子（T010，城市布局）；回放时以文件头为准
    bool seedGiven = false;         // 命令行里显式给了 --seed
    // --set 组.名=值（可多次）：本次运行临时覆盖 tuning，不写回文件（Q40、D063）。
    // 用途：回归旧回放时关掉后来加的东西，比如 --set cars.enabled=0
    std::vector<std::pair<std::string, double>> sets;
    bool help = false;
};

// 解析失败返回 false，并在 err 中给出原因。
bool parseCli(int argc, const char* const* argv, CliArgs& out, std::string& err);
// 试玩模式的默认值：没指定场景就进 playtest；不是回放时自动录制到 out/playtest_<timestamp>.txt
void applyPlaytestDefaults(CliArgs& args, const std::string& timestamp);
const char* cliUsage();

}  // namespace core
