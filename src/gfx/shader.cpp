#include "gfx/shader.h"

#include <glad/gl.h>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <regex>
#include <sstream>
#include <vector>

#include "core/paths.h"

namespace gfx {
namespace {

std::vector<Shader*>& registry() {
    static std::vector<Shader*> r;
    return r;
}
int g_compileErrors = 0;

bool readFile(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    out = ss.str();
    return true;
}

std::filesystem::file_time_type mtime(const std::string& path) {
    std::error_code ec;
    auto t = std::filesystem::last_write_time(path, ec);
    return ec ? std::filesystem::file_time_type{} : t;
}

// 编译一个阶段。失败返回 0 并打印带文件名和行号的日志。
GLuint compileStage(GLenum type, const std::string& relPath) {
    std::string src;
    if (!readFile(core::projectPath(relPath), src)) {
        std::fprintf(stderr, "[SHADER ERROR] 读不到文件 %s\n", relPath.c_str());
        ++g_compileErrors;
        return 0;
    }
    GLuint s = glCreateShader(type);
    const char* p = src.c_str();
    glShaderSource(s, 1, &p, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetShaderiv(s, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(std::max(len, 1)), '\0');
        glGetShaderInfoLog(s, len, nullptr, log.data());
        std::fprintf(stderr, "[SHADER ERROR] 编译失败：\n%s", formatShaderLog(relPath, log).c_str());
        ++g_compileErrors;
        glDeleteShader(s);
        return 0;
    }
    return s;
}

}  // namespace

std::string formatShaderLog(const std::string& file, const std::string& log) {
    // NVIDIA: "0(12) : error C1008: ..."；AMD/Intel 常见: "ERROR: 0:12: ..."
    static const std::regex nv(R"(^\s*\d+\((\d+)\)\s*:\s*(.*)$)");
    static const std::regex amd(R"(^\s*(ERROR|WARNING):\s*\d+:(\d+):\s*(.*)$)");
    std::istringstream in(log);
    std::ostringstream out;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.find_first_not_of('\0') == std::string::npos) continue;
        std::smatch m;
        if (std::regex_match(line, m, nv)) out << file << ':' << m[1] << ": " << m[2] << '\n';
        else if (std::regex_match(line, m, amd)) out << file << ':' << m[2] << ": " << m[1] << ": " << m[3] << '\n';
        else out << line << '\n';
    }
    return out.str();
}

Shader::Shader() { registry().push_back(this); }

Shader::~Shader() {
    auto& r = registry();
    r.erase(std::remove(r.begin(), r.end(), this), r.end());
    if (m_program) glDeleteProgram(m_program);
}

bool Shader::load(const std::string& vertPath, const std::string& fragPath) {
    m_vertPath = vertPath;
    m_fragPath = fragPath;
    m_vertTime = mtime(core::projectPath(vertPath));
    m_fragTime = mtime(core::projectPath(fragPath));
    unsigned prog = 0;
    if (!build(prog)) return false;
    m_program = prog;
    return true;
}

bool Shader::build(unsigned& outProgram) {
    GLuint vs = compileStage(GL_VERTEX_SHADER, m_vertPath);
    GLuint fs = vs ? compileStage(GL_FRAGMENT_SHADER, m_fragPath) : 0;
    if (!vs || !fs) {
        if (vs) glDeleteShader(vs);
        return false;
    }
    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);  // 链接后各阶段的对象就不需要了
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetProgramiv(prog, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(std::max(len, 1)), '\0');
        glGetProgramInfoLog(prog, len, nullptr, log.data());
        std::fprintf(stderr, "[SHADER ERROR] 链接失败（%s + %s）：\n%s\n", m_vertPath.c_str(), m_fragPath.c_str(),
                     log.c_str());
        ++g_compileErrors;
        glDeleteProgram(prog);
        return false;
    }
    outProgram = prog;
    return true;
}

void Shader::use() const { glUseProgram(m_program); }

int Shader::location(const char* name) {
    auto it = m_locations.find(name);
    if (it != m_locations.end()) return it->second;
    const int loc = glGetUniformLocation(m_program, name);
    m_locations.emplace(name, loc);
    return loc;
}

void Shader::set(const char* name, float v) { glUniform1f(location(name), v); }
void Shader::set(const char* name, const glm::vec2& v) { glUniform2fv(location(name), 1, glm::value_ptr(v)); }
void Shader::set(const char* name, const glm::vec3& v) { glUniform3fv(location(name), 1, glm::value_ptr(v)); }
void Shader::set(const char* name, const glm::mat4& m) {
    glUniformMatrix4fv(location(name), 1, GL_FALSE, glm::value_ptr(m));
}

bool Shader::reloadIfChanged() {
    if (m_vertPath.empty()) return false;
    const auto vt = mtime(core::projectPath(m_vertPath));
    const auto ft = mtime(core::projectPath(m_fragPath));
    if (vt == m_vertTime && ft == m_fragTime) return false;
    // 先记下新的修改时间：编译失败时不会每 0.5 秒重复报同一个错，等下次保存再试
    m_vertTime = vt;
    m_fragTime = ft;
    const auto newest = std::max(vt, ft);

    unsigned prog = 0;
    if (!build(prog)) {
        std::fprintf(stderr, "[WARN] 着色器 %s 重载失败，继续使用旧版本\n", m_fragPath.c_str());
        return false;
    }
    if (m_program) glDeleteProgram(m_program);
    m_program = prog;
    m_locations.clear();  // 新程序里 uniform 的位置可能变了

    // 检测延迟 = 现在 − 文件被保存的时刻
    const auto savedAt = std::chrono::clock_cast<std::chrono::system_clock>(newest);
    const double latency = std::chrono::duration<double>(std::chrono::system_clock::now() - savedAt).count();
    std::fprintf(stderr, "[INFO] 着色器已重载：%s（保存后 %.2f s 生效）\n", m_fragPath.c_str(), latency);
    return true;
}

void Shader::pollAll(double nowSeconds) {
    static double last = -1.0;
    if (last >= 0.0 && nowSeconds - last < 0.5) return;
    last = nowSeconds;
    for (Shader* s : registry()) s->reloadIfChanged();
}

int Shader::compileErrorCount() { return g_compileErrors; }

}  // namespace gfx
