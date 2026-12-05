#include "gfx/postprocess.h"

#include <glad/gl.h>

#include <cmath>

#include "core/tuning.h"

namespace gfx {

PostProcess::PostProcess() {
    auto& t = core::Tuning::instance();
    t.def("post.exposure", 1.4, 0.05, 8.0, "曝光（T019）：HDR 亮度先乘它再做色调映射。相当于相机的光圈 / 快门，越大越亮");
    t.def("post.tonemap", 2, 0, 2, "色调曲线（T019）：0 不映射（> 1 直接截断成白）、1 Reinhard、2 ACES（默认）");
}

PostProcess::~PostProcess() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
}

bool PostProcess::begin(int w, int h, const glm::vec3& clearLinear) {
    if (!m_glTried) {
        m_glTried = true;
        // 顶点着色器借用天空的全屏三角形（用 gl_VertexID 生成顶点，不需要顶点数据）
        m_tonemap.load("shaders/sky.vert", "shaders/post/tonemap.frag");
        glCreateVertexArrays(1, &m_vao);
    }
    if (!m_hdr.ensureSize(w, h)) return false;
    m_hdr.bind();
    glClearColor(clearLinear.r, clearLinear.g, clearLinear.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    return true;
}

void PostProcess::resolveTo(int x, int y, int w, int h) {
    Framebuffer::bindDefault();
    glViewport(x, y, w, h);
    if (!m_tonemap.loaded() || w <= 0 || h <= 0) return;
    const auto& t = core::Tuning::instance();
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    m_tonemap.use();
    m_tonemap.set("uExposure", static_cast<float>(t.f("post.exposure")));
    m_tonemap.set("uMode", static_cast<float>(std::lround(t.f("post.tonemap"))));
    glBindTextureUnit(0, m_hdr.colorTexture());
    glBindVertexArray(m_vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

}  // namespace gfx
