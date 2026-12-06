#include "gfx/sky.h"

#include <glad/gl.h>

#include <chrono>
#include <cmath>
#include <cstdio>

namespace gfx {

Sky::~Sky() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
}

void Sky::initGL() {
    m_glTried = true;
    // 三个着色器都用 sky.vert 的全屏三角形（gl_VertexID 生成顶点，不需要顶点数据）
    m_bake.load("shaders/sky.vert", "shaders/ibl/sky_bake.frag");
    m_skybox.load("shaders/sky.vert", "shaders/skybox.frag");
    m_gradient.load("shaders/sky.vert", "shaders/sky.frag");
    glCreateVertexArrays(1, &m_vao);
}

bool Sky::update(const Params& p) {
    if (!m_glTried) initGL();
    if (!m_bake.loaded()) return false;
    // 着色器热重载后程序号会变：那时也要重烘
    if (m_ready && p == m_baked && m_bakedProgram == m_bake.id()) return false;
    m_bakedProgram = m_bake.id();

    glFinish();
    const auto t0 = std::chrono::steady_clock::now();
    const float sunCos = std::cos(p.sunSizeDeg * 3.14159265358979f / 180.0f);
    auto bake = [&](CubeMap& cube, int size, float disk) {
        const int mips = static_cast<int>(std::floor(std::log2(static_cast<float>(size)))) + 1;
        cube.ensure(size, mips);
        renderToCube(cube, 0, m_bake, [&](Shader& sh, int face) {
            sh.set("uFace", static_cast<float>(face));
            sh.set("uHorizon", p.horizon);
            sh.set("uZenith", p.zenith);
            sh.set("uIntensity", p.intensity);
            sh.set("uBlendPow", p.blendPow);
            sh.set("uBelow", p.below);
            sh.set("uHorizonSoft", p.horizonSoft);
            sh.set("uSunDir", glm::normalize(p.sunDir));
            sh.set("uSunColor", p.sunColor);
            sh.set("uSunDisk", disk);
            sh.set("uSunCos", sunCos);
            sh.set("uGlow", p.glow);
            sh.set("uGlowPow", p.glowPow);
        });
        cube.generateMips();  // IBL 预计算要从模糊的 mip 采样
    };
    bake(m_display, p.size, p.sunDisk);  // 给眼睛看的：带太阳圆盘
    bake(m_iblSrc, p.iblSize, 0.0f);     // 给 IBL 的：不带圆盘（太阳是直射光，不能算两遍）
    glFinish();
    m_lastMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "[INFO] 天空盒烘焙 %.1f ms（%d² + IBL 源图 %d²）\n", m_lastMs, p.size, p.iblSize);
    m_baked = p;
    m_ready = true;
    return true;
}

void Sky::drawCube(const glm::mat4& invViewProj, const glm::vec3& eye) {
    if (!m_ready || !m_skybox.loaded()) return;
    m_skybox.use();
    m_skybox.set("uInvViewProj", invViewProj);
    m_skybox.set("uCamPos", eye);
    glBindTextureUnit(0, m_display.texture());
    glBindVertexArray(m_vao);
    glDisable(GL_DEPTH_TEST);  // 天空最先画、在最远处：之后的物体都盖在它上面
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void Sky::drawGradient(const glm::vec3& horizon, const glm::vec3& zenith, float vignette, float intensity) {
    if (!m_glTried) initGL();
    if (!m_gradient.loaded()) return;
    m_gradient.use();
    m_gradient.set("uHorizon", horizon);
    m_gradient.set("uZenith", zenith);
    m_gradient.set("uVignette", vignette);
    m_gradient.set("uIntensity", intensity);
    glBindVertexArray(m_vao);
    glDisable(GL_DEPTH_TEST);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

}  // namespace gfx
