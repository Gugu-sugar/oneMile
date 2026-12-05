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
// T019：先展开 #include，用到的文件都追加进 deps（热重载时检查它们的修改时间）
GLuint compileStage(GLenum type, const std::string& relPath, std::vector<std::string>& deps) {
    std::string raw;
    deps.push_back(relPath);
    if (!readFile(core::projectPath(relPath), raw)) {
        std::fprintf(stderr, "[SHADER ERROR] 读不到文件 %s\n", relPath.c_str());
        ++g_compileErrors;
        return 0;
    }
    std::string src, err;
    std::vector<std::string> files{relPath};
    const auto reader = [](const std::string& rel, std::string& out) { return readFile(core::projectPath(rel), out); };
    const bool expanded = expandIncludes(raw, reader, src, files, err);
    deps.insert(deps.end(), files.begin() + 1, files.end());
    if (!expanded) {
        std::fprintf(stderr, "[SHADER ERROR] %s：%s\n", relPath.c_str(), err.c_str());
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
        std::fprintf(stderr, "[SHADER ERROR] 编译失败：\n%s", formatShaderLog(files, log).c_str());
        ++g_compileErrors;
        glDeleteShader(s);
        return 0;
    }
    return s;
}

}  // namespace

bool expandIncludes(const std::string& src, const std::function<bool(const std::string&, std::string&)>& read,
                    std::string& out, std::vector<std::string>& files, std::string& error) {
    // 原始字符串换了定界符 re：模式里有 )" 这个组合，默认的 R"(...)" 会在那里提前结束
    static const std::regex inc(R"re(^\s*#\s*include\s*"([^"]+)"\s*$)re");
    std::istringstream in(src);
    std::ostringstream o;
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::smatch m;
        if (line.find("#include") == std::string::npos || !std::regex_match(line, m, inc)) {
            o << line << '\n';
            continue;
        }
        const std::string rel = "shaders/" + m[1].str();
        std::string body;
        if (!read(rel, body)) {
            error = "第 " + std::to_string(lineNo) + " 行 #include 读不到 " + rel;
            return false;
        }
        if (body.find("#include") != std::string::npos) {
            std::istringstream b(body);
            std::string bl;
            while (std::getline(b, bl)) {
                std::smatch bm;
                if (!bl.empty() && bl.back() == '\r') bl.pop_back();
                if (std::regex_match(bl, bm, inc)) {
                    error = rel + " 里又有 #include（只支持一层）";
                    return false;
                }
            }
        }
        files.push_back(rel);
        o << "#line 1 " << (files.size() - 1) << '\n' << body;
        if (!body.empty() && body.back() != '\n') o << '\n';
        o << "#line " << (lineNo + 1) << " 0\n";
    }
    out = o.str();
    return true;
}

std::string formatShaderLog(const std::string& file, const std::string& log) {
    return formatShaderLog(std::vector<std::string>{file}, log);
}

std::string formatShaderLog(const std::vector<std::string>& files, const std::string& log) {
    // NVIDIA: "0(12) : error C1008: ..."；AMD/Intel 常见: "ERROR: 0:12: ..."。前一个数是源串号（T019：#line 设的）
    static const std::regex nv(R"(^\s*(\d+)\((\d+)\)\s*:\s*(.*)$)");
    static const std::regex amd(R"(^\s*(ERROR|WARNING):\s*(\d+):(\d+):\s*(.*)$)");
    const auto fileOf = [&](const std::string& idx) -> const std::string& {
        const size_t k = static_cast<size_t>(std::stoul(idx));
        return k < files.size() ? files[k] : files[0];
    };
    std::istringstream in(log);
    std::ostringstream out;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.find_first_not_of('\0') == std::string::npos) continue;
        std::smatch m;
        if (std::regex_match(line, m, nv)) out << fileOf(m[1]) << ':' << m[2] << ": " << m[3] << '\n';
        else if (std::regex_match(line, m, amd)) out << fileOf(m[2]) << ':' << m[3] << ": " << m[1] << ": " << m[4] << '\n';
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
    unsigned prog = 0;
    if (!build(prog)) return false;
    m_program = prog;
    return true;
}

bool Shader::build(unsigned& outProgram) {
    // 先把这次用到的文件和修改时间记下来（失败也记：编译失败时不会每 0.5 秒重复报同一个错，等下次保存再试）。
    // 失败时只编了一部分，用到的文件可能不全，所以和旧的表取并集
    std::vector<std::string> deps;
    GLuint vs = compileStage(GL_VERTEX_SHADER, m_vertPath, deps);
    GLuint fs = vs ? compileStage(GL_FRAGMENT_SHADER, m_fragPath, deps) : 0;
    if (!vs || !fs) {
        for (const auto& d : m_deps) deps.push_back(d.first);
    }
    std::sort(deps.begin(), deps.end());
    deps.erase(std::unique(deps.begin(), deps.end()), deps.end());
    m_deps.clear();
    for (const auto& d : deps) m_deps.emplace_back(d, mtime(core::projectPath(d)));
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
    // 任何一个用到的文件（包括 #include 进来的，T019）变了就重编译
    std::filesystem::file_time_type newest{};
    bool changed = false;
    for (const auto& [path, t] : m_deps) {
        const auto now = mtime(core::projectPath(path));
        if (now != t) changed = true;
        newest = std::max(newest, now);
    }
    if (!changed) return false;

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
