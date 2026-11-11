#pragma once
#include "core/cli.h"

namespace core {

// 程序主体：创建窗口和 ImGui，运行帧循环。返回进程退出码：
//   0 正常；1 启动失败（参数、场景、回放文件等）；2 运行中出现了意外的 GL 错误
int runApp(const CliArgs& args);

}  // namespace core
