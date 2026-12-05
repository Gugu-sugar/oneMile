#pragma once
#include <filesystem>
#include <functional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

namespace gfx {

// 着色器程序（顶点 + 片元），支持热重载。
//
// 着色器是跑在 GPU 上的小程序：顶点着色器对每个顶点执行一次（课上的 MVP 变换写在这里），
// 片元着色器对光栅化产生的每个像素执行一次（课上的光照公式写在这里）。
//
// 热重载：所有 Shader 对象登记在一张全局表里，app 每 0.5 秒调用 pollAll() 检查文件修改时间；
// 文件变了就重新编译，**失败时继续用旧程序**并打印 [SHADER ERROR] 文件:行: 信息，画面不会黑掉。
class Shader {
public:
    Shader();
    ~Shader();
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    // 路径相对于项目根目录，例如 load("shaders/sky.vert", "shaders/sky.frag")
    bool load(const std::string& vertPath, const std::string& fragPath);
    bool loaded() const { return m_program != 0; }
    void use() const;
    unsigned id() const { return m_program; }

    // 设置 uniform（调用前需先 use()）。名字找不到时静默忽略（GLSL 编译器会删掉没用到的 uniform）。
    void set(const char* name, float v);
    void set(const char* name, const glm::vec2& v);
    void set(const char* name, const glm::vec3& v);
    void set(const char* name, const glm::mat4& m);

    // 检查文件是否修改，修改了就重编译。返回是否成功换上了新程序。
    bool reloadIfChanged();
    // 检查所有已登记的着色器（app 每帧调用，内部按 0.5 秒节流）
    static void pollAll(double nowSeconds);
    // 启动以来的着色器编译失败次数（自测用）
    static int compileErrorCount();

private:
    bool build(unsigned& outProgram);
    int location(const char* name);

    std::string m_vertPath, m_fragPath;
    // 这个程序用到的所有文件（两个阶段的主文件 + 它们 #include 的文件）和上次编译时的修改时间（T019）
    std::vector<std::pair<std::string, std::filesystem::file_time_type>> m_deps;
    unsigned m_program = 0;
    std::unordered_map<std::string, int> m_locations;
};

// 把驱动的编译日志（如 NVIDIA 的 "0(12) : error C1008: ..."）改写成 "文件:12: error C1008: ..."，
// 方便直接点击跳转。不认识的行原样保留。
std::string formatShaderLog(const std::string& file, const std::string& log);
// T019：带 #include 时，日志里的「源串号」（NVIDIA 的 "1(12)"、AMD 的 "1:12" 里前一个数）对应 files[源串号]。
// files[0] 是主文件，之后依次是被包含的文件；串号超出范围时用 files[0]。
std::string formatShaderLog(const std::vector<std::string>& files, const std::string& log);

// T019：展开 GLSL 源码里的 `#include "相对 shaders/ 的路径"`（只展开一层，被包含的文件里不能再 include）。
// 每个被包含的文件前后插入 `#line`，让驱动报错时的「源串号 + 行号」能对回原文件：
//   #line 1 k        —— 下一行是第 k 个文件的第 1 行（k 从 1 起）
//   #line n+1 0      —— 回到主文件，下一行是主文件的第 n+1 行（n 是 #include 所在行）
// read(相对路径, 输出内容) 返回是否读到；files 依次追加被包含文件的相对路径（含 "shaders/" 前缀）。
// 返回 false 时 error 里是可读的原因（读不到文件、嵌套 include、格式不对）。
bool expandIncludes(const std::string& src, const std::function<bool(const std::string&, std::string&)>& read,
                    std::string& out, std::vector<std::string>& files, std::string& error);

}  // namespace gfx
