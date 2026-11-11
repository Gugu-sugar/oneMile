#pragma once
#include <filesystem>
#include <string>
#include <unordered_map>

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
    std::filesystem::file_time_type m_vertTime{}, m_fragTime{};
    unsigned m_program = 0;
    std::unordered_map<std::string, int> m_locations;
};

// 把驱动的编译日志（如 NVIDIA 的 "0(12) : error C1008: ..."）改写成 "文件:12: error C1008: ..."，
// 方便直接点击跳转。不认识的行原样保留。
std::string formatShaderLog(const std::string& file, const std::string& log);

}  // namespace gfx
