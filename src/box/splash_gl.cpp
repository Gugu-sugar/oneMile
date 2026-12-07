#include "box/splash_gl.h"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>

namespace box {

SplashGL::~SplashGL() {
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_sheetVbo) glDeleteBuffers(1, &m_sheetVbo);
    if (m_sheetEbo) glDeleteBuffers(1, &m_sheetEbo);
    if (m_sheetVao) glDeleteVertexArrays(1, &m_sheetVao);
}

bool SplashGL::ensure() {
    if (m_tried) return m_vao != 0 && m_shader.loaded();
    m_tried = true;
    m_shader.load("shaders/splash.vert", "shaders/splash.frag");
    m_sheetShader.load("shaders/splash_sheet.vert", "shaders/splash_sheet.frag");
    // 液膜：每个顶点 位置 + 法线，按三角形下标画
    glCreateVertexArrays(1, &m_sheetVao);
    glCreateBuffers(1, &m_sheetVbo);
    glCreateBuffers(1, &m_sheetEbo);
    glVertexArrayVertexBuffer(m_sheetVao, 0, m_sheetVbo, 0, sizeof(SheetVertex));
    glVertexArrayElementBuffer(m_sheetVao, m_sheetEbo);
    for (GLuint a = 0; a < 2; ++a) {
        glEnableVertexArrayAttrib(m_sheetVao, a);
        glVertexArrayAttribFormat(m_sheetVao, a, 3, GL_FLOAT, GL_FALSE, a * sizeof(glm::vec3));
        glVertexArrayAttribBinding(m_sheetVao, a, 0);
    }
    glCreateVertexArrays(1, &m_vao);
    glCreateBuffers(1, &m_vbo);
    // 实例属性：0 = 位置 + 半径，1 = 速度，2 = 形状。除数 1：每画完一个实例（4 个顶点）才前进一格（同 gfx::InstancedMesh）
    glVertexArrayVertexBuffer(m_vao, 0, m_vbo, 0, sizeof(Instance));
    glVertexArrayBindingDivisor(m_vao, 0, 1);
    for (GLuint a = 0; a < 3; ++a) {
        glEnableVertexArrayAttrib(m_vao, a);
        glVertexArrayAttribFormat(m_vao, a, 4, GL_FLOAT, GL_FALSE, a * sizeof(glm::vec4));
        glVertexArrayAttribBinding(m_vao, a, 0);
    }
    return m_shader.loaded();
}

int SplashGL::upload(const Splash& splash, double alpha, float radiusScale) {
    m_count = 0;
    if (splash.particles().empty() || !ensure()) return 0;
    constexpr double kPi = 3.14159265358979323846;
    m_data.clear();
    const auto& parts = splash.particles();
    for (size_t i = 0; i < parts.size(); ++i) {
        const SplashParticle& q = parts[i];
        if (i < m_inSheet.size() && m_inSheet[i]) continue;  // 已经画进液膜网格
        // 渲染插值：物理 120 Hz、画面可能 60 或 144 Hz，在上一步和这一步的位置之间取 alpha
        const glm::dvec3 p = glm::mix(q.prevPos, q.pos, alpha);
        const double r = std::cbrt(3.0 * q.volume / (4.0 * kPi)) * radiusScale;  // V = 4/3·π·r³
        // 年龄也插值：q.age 是这一步末尾的，画面在这一步之前 (1 − alpha)·dt
        const double age = std::max(0.0, q.age - (1.0 - alpha) * splash.lastDt());
        m_data.push_back({glm::vec4(glm::vec3(p), static_cast<float>(r)), glm::vec4(glm::vec3(q.vel), 0.0f),
                          glm::vec4(q.seed, static_cast<float>(age), q.generation == 0 ? 1.0f : 0.0f, 0.0f)});
    }
    if (m_data.size() > m_capacity) {
        // 缓冲不够大：重新分配（按 2 倍，避免反复分配）。glNamedBufferData 会丢掉旧的存储
        m_capacity = std::max<size_t>(m_data.size(), 2 * m_capacity);
        glNamedBufferData(m_vbo, static_cast<GLsizeiptr>(m_capacity * sizeof(Instance)), nullptr, GL_STREAM_DRAW);
    }
    glNamedBufferSubData(m_vbo, 0, static_cast<GLsizeiptr>(m_data.size() * sizeof(Instance)), m_data.data());
    m_count = static_cast<int>(m_data.size());
    return m_count;
}

void SplashGL::draw() const {
    if (m_count <= 0) return;
    glBindVertexArray(m_vao);
    glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, m_count);
}

int SplashGL::uploadSheet(const Splash& splash, const SplashParams& p, double alpha) {
    m_sheetIndices = 0;
    const auto& parts = splash.particles();
    m_inSheet.assign(parts.size(), 0);
    if (!p.sheet || parts.empty() || !ensure()) return 0;
    splash.sheetTriangles(p, m_tris);
    if (m_tris.empty()) return 0;
    // 只把用到的点放进顶点缓冲（下标重新编号）
    m_remap.assign(parts.size(), -1);
    m_sheetV.clear();
    m_sheetI.clear();
    for (int idx : m_tris) {
        if (m_remap[idx] < 0) {
            m_remap[idx] = static_cast<int>(m_sheetV.size());
            const SplashParticle& q = parts[idx];
            m_sheetV.push_back({glm::vec3(glm::mix(q.prevPos, q.pos, alpha)), glm::vec3(0.0f)});
            m_inSheet[idx] = 1;
        }
        m_sheetI.push_back(static_cast<unsigned>(m_remap[idx]));
    }
    // 顶点法线：周围三角形的法线按面积加权相加（叉积的长度 = 2 × 面积，不先归一化正好就是面积加权）
    for (size_t t = 0; t + 2 < m_sheetI.size(); t += 3) {
        SheetVertex& a = m_sheetV[m_sheetI[t]];
        SheetVertex& b = m_sheetV[m_sheetI[t + 1]];
        SheetVertex& c = m_sheetV[m_sheetI[t + 2]];
        const glm::vec3 n = glm::cross(b.pos - a.pos, c.pos - a.pos);
        a.normal += n;
        b.normal += n;
        c.normal += n;
    }
    for (SheetVertex& v : m_sheetV) {
        const float len = glm::length(v.normal);
        v.normal = len > 1e-12f ? v.normal / len : glm::vec3(0.0f, 1.0f, 0.0f);
    }
    if (m_sheetV.size() > m_sheetVCap) {
        m_sheetVCap = std::max<size_t>(m_sheetV.size(), 2 * m_sheetVCap);
        glNamedBufferData(m_sheetVbo, static_cast<GLsizeiptr>(m_sheetVCap * sizeof(SheetVertex)), nullptr,
                          GL_STREAM_DRAW);
    }
    if (m_sheetI.size() > m_sheetICap) {
        m_sheetICap = std::max<size_t>(m_sheetI.size(), 2 * m_sheetICap);
        glNamedBufferData(m_sheetEbo, static_cast<GLsizeiptr>(m_sheetICap * sizeof(unsigned)), nullptr,
                          GL_STREAM_DRAW);
    }
    glNamedBufferSubData(m_sheetVbo, 0, static_cast<GLsizeiptr>(m_sheetV.size() * sizeof(SheetVertex)),
                         m_sheetV.data());
    glNamedBufferSubData(m_sheetEbo, 0, static_cast<GLsizeiptr>(m_sheetI.size() * sizeof(unsigned)),
                         m_sheetI.data());
    m_sheetIndices = static_cast<int>(m_sheetI.size());
    return m_sheetIndices / 3;
}

void SplashGL::drawSheet() const {
    if (m_sheetIndices <= 0) return;
    const GLboolean cull = glIsEnabled(GL_CULL_FACE);
    if (cull) glDisable(GL_CULL_FACE);  // 膜是双面的
    glBindVertexArray(m_sheetVao);
    glDrawElements(GL_TRIANGLES, m_sheetIndices, GL_UNSIGNED_INT, nullptr);
    if (cull) glEnable(GL_CULL_FACE);
}

}  // namespace box
