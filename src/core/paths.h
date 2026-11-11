#pragma once
#include <string>

namespace core {

// 项目根目录（shaders/、config/ 都相对于它）。app 启动时设置，默认是编译期的 PROJECT_ROOT。
void setProjectRoot(const std::string& root);
const std::string& projectRoot();
// 拼出项目内文件的完整路径，例如 projectPath("shaders/sky.frag")
std::string projectPath(const std::string& relative);

}  // namespace core
