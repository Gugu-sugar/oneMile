#include "box/fluid_surface_gl.h"
#include <glad/gl.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace box {
void FluidSurfaceGL::collectQuery(int slot, bool wait) {
    if (!m_queryPending[slot]) return;
    GLint ready = GL_FALSE;
    glGetQueryObjectiv(m_queries[slot], GL_QUERY_RESULT_AVAILABLE, &ready);
    if (!ready && !wait) return;
    GLuint64 ns = 0; glGetQueryObjectui64v(m_queries[slot], GL_QUERY_RESULT, &ns);
    const double ms = static_cast<double>(ns) * 1e-6;
    m_gpuMs += ms; m_gpuMaxMs = std::max(m_gpuMaxMs, ms); ++m_gpuSamples;
    m_queryPending[slot] = false;
}
void FluidSurfaceGL::destroyTargets() {
    glDeleteFramebuffers(5, m_fbo); glDeleteTextures(5, m_tex); glDeleteTextures(2, m_depth);
    std::fill(std::begin(m_fbo), std::end(m_fbo), 0u);
    std::fill(std::begin(m_tex), std::end(m_tex), 0u);
    std::fill(std::begin(m_depth), std::end(m_depth), 0u);
    m_w = m_h = 0;
}
FluidSurfaceGL::~FluidSurfaceGL() {
    if (!m_tried) return;
    for (int i = 0; i < 4; ++i) collectQuery(i, true);
    if (m_gpuSamples) std::fprintf(stderr, "[INFO] A+ SSFR GPU: %u samples, mean %.3f ms, max %.3f ms\n",
                                  m_gpuSamples, m_gpuMs / m_gpuSamples, m_gpuMaxMs);
    glDeleteQueries(4, m_queries);
    destroyTargets();
    glDeleteVertexArrays(1, &m_vao); glDeleteVertexArrays(1, &m_empty); glDeleteBuffers(1, &m_vbo);
}
bool FluidSurfaceGL::ensure(int w, int h) {
    if (!m_tried) {
        m_tried = true;
        m_particle.load("shaders/fluid/particle.vert", "shaders/fluid/particle.frag");
        m_soup.load("shaders/fluid/soup.vert", "shaders/fluid/soup.frag");
        m_filter.load("shaders/fluid/fullscreen.vert", "shaders/fluid/filter.frag");
        m_composite.load("shaders/fluid/fullscreen.vert", "shaders/fluid/composite.frag");
        glCreateVertexArrays(1, &m_vao); glCreateVertexArrays(1, &m_empty); glCreateBuffers(1, &m_vbo);
        glGenQueries(4, m_queries);
        glVertexArrayVertexBuffer(m_vao, 0, m_vbo, 0, sizeof(glm::vec4));
        glEnableVertexArrayAttrib(m_vao, 0);
        glVertexArrayAttribFormat(m_vao, 0, 4, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(m_vao, 0, 0); glVertexArrayBindingDivisor(m_vao, 0, 1);
    }
    if (!m_particle.loaded() || !m_soup.loaded() || !m_filter.loaded() || !m_composite.loaded()) return false;
    if (w == m_w && h == m_h) return true;
    destroyTargets();
    glCreateFramebuffers(5, m_fbo); glCreateTextures(GL_TEXTURE_2D, 5, m_tex);
    glCreateTextures(GL_TEXTURE_2D, 2, m_depth);
    for (int i = 0; i < 5; ++i) {
        glTextureStorage2D(m_tex[i], 1, i == 0 ? GL_RGBA16F : GL_R32F, w, h);
        glTextureParameteri(m_tex[i], GL_TEXTURE_MIN_FILTER, i == 0 ? GL_LINEAR : GL_NEAREST);
        glTextureParameteri(m_tex[i], GL_TEXTURE_MAG_FILTER, i == 0 ? GL_LINEAR : GL_NEAREST);
        glTextureParameteri(m_tex[i], GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(m_tex[i], GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glNamedFramebufferTexture(m_fbo[i], GL_COLOR_ATTACHMENT0, m_tex[i], 0);
        if (i < 2) {
            // 与宿主 HDR 深度同为 D24，允许精确 blit。
            glTextureStorage2D(m_depth[i], 1, GL_DEPTH_COMPONENT24, w, h);
            glTextureParameteri(m_depth[i], GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTextureParameteri(m_depth[i], GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTextureParameteri(m_depth[i], GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTextureParameteri(m_depth[i], GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glNamedFramebufferTexture(m_fbo[i], GL_DEPTH_ATTACHMENT, m_depth[i], 0);
        }
        if (glCheckNamedFramebufferStatus(m_fbo[i], GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            std::fprintf(stderr, "[WARN] A+ SSFR framebuffer incomplete\n");
            destroyTargets(); return false;
        }
    }
    m_w = w; m_h = h;
    return true;
}
bool FluidSurfaceGL::render(const Splash& splash, const SplashWorld& world, double alpha,
    const glm::mat4& view, const glm::mat4& proj, int w, int h, float clarity,
    const glm::vec3& color, float roughness, float radiusScale, int iterations, float filterRadius,
    const std::function<void(gfx::Shader&)>& soup, const std::function<void(gfx::Shader&)>& lights) {
    if (!ensure(w, h)) return false;
    const int querySlot = static_cast<int>(m_frame++ % 4);
    collectQuery(querySlot, false);
    const bool timing = !m_queryPending[querySlot];
    if (timing) glBeginQuery(GL_TIME_ELAPSED, m_queries[querySlot]);
    GLint host = 0, readHost = 0, viewport[4];
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &host); glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readHost);
    glGetIntegerv(GL_VIEWPORT, viewport);
    const GLboolean cull = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glBlitNamedFramebuffer(static_cast<GLuint>(host), m_fbo[0], 0, 0, w, h, 0, 0, w, h,
                          GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glViewport(0, 0, w, h);
    std::vector<glm::vec4> points;
    const float scale = std::max(radiusScale, 1.0f);
    for (const auto& q : splash.particles()) {
        const glm::vec3 pos(glm::mix(q.prevPos, q.pos, alpha));
        const double volume = std::max(q.volume, 0.0);
        if (volume == 0.0) continue;
        // 出生约两步内，沿真实出流方向铺一个短过渡。分摊原粒子体积，不额外加一圈汤。
        const bool bridge = q.generation == 0 && q.age <= 2.0 * splash.lastDt();
        const int samples = bridge ? 3 : 1;
        const float r = static_cast<float>(std::cbrt(3.0 * volume / (4.0 * 3.141592653589793 * samples))) * scale;
        glm::vec3 start = pos;
        const float radial = std::hypot(pos.x, pos.z);
        if (bridge && radial > 1e-6f) {
            const float lip = static_cast<float>(world.lipRadius - 0.003);
            start = glm::vec3(pos.x * lip / radial, static_cast<float>(world.rimTopY + 0.001), pos.z * lip / radial);
        }
        for (int k = 0; k < samples; ++k)
            points.emplace_back(glm::mix(start, pos, samples == 1 ? 1.0f : static_cast<float>(k) / (samples - 1)), r);
    }
    glNamedBufferData(m_vbo, static_cast<GLsizeiptr>(points.size() * sizeof(glm::vec4)), points.data(), GL_STREAM_DRAW);
    const glm::vec2 size(static_cast<float>(w), static_cast<float>(h));
    const auto setup = [&](gfx::Shader& sh, float pass) {
        sh.use(); sh.set("uView", view); sh.set("uProj", proj); sh.set("uInvProj", glm::inverse(proj));
        sh.set("uSize", size); sh.set("uPass", pass); sh.set("uRadiusScale", scale);
    };
    glBindTextureUnit(0, m_depth[0]);
    const float zero[4] = {0, 0, 0, 0}, one = 1.0f;
    for (int pass = 0; pass < 2; ++pass) {
        glBindFramebuffer(GL_FRAMEBUFFER, m_fbo[pass == 0 ? 1 : 2]);
        glClearBufferfv(GL_COLOR, 0, zero);
        if (pass == 0) {
            glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LESS); glDepthMask(GL_TRUE);
            glDisable(GL_BLEND); glClearBufferfv(GL_DEPTH, 0, &one);
        } else {
            glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE);
            glEnable(GL_BLEND); glBlendEquation(GL_FUNC_ADD); glBlendFunc(GL_ONE, GL_ONE);
            glBindTextureUnit(1, m_tex[1]);
        }
        setup(m_soup, static_cast<float>(pass)); soup(m_soup);
        setup(m_particle, static_cast<float>(pass));
        glBindVertexArray(m_vao);
        glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, static_cast<GLsizei>(points.size()));
    }
    glDisable(GL_BLEND); glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE);
    unsigned source = m_tex[1];
    for (int i = 0; i < std::clamp(iterations, 0, 4); ++i) {
        const int target = 3 + i % 2;
        glBindFramebuffer(GL_FRAMEBUFFER, m_fbo[target]);
        m_filter.use(); m_filter.set("uSize", size); m_filter.set("uProj", proj);
        m_filter.set("uRadius", filterRadius);
        glBindTextureUnit(0, source); glBindVertexArray(m_empty); glDrawArrays(GL_TRIANGLES, 0, 3);
        source = m_tex[target];
    }
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(host));
    glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LESS);
    m_composite.use(); lights(m_composite);
    m_composite.set("uInvProj", glm::inverse(proj)); m_composite.set("uInvView", glm::inverse(view));
    m_composite.set("uProj", proj); m_composite.set("uSize", size);
    m_composite.set("uColor", color); m_composite.set("uClarity", clarity); m_composite.set("uRoughness", roughness);
    glBindTextureUnit(0, source); glBindTextureUnit(1, m_tex[2]);
    glBindTextureUnit(2, m_tex[0]); glBindTextureUnit(3, m_depth[0]);
    glBindVertexArray(m_empty); glDrawArrays(GL_TRIANGLES, 0, 3);
    if (cull) glEnable(GL_CULL_FACE);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(readHost));
    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
    if (timing) { glEndQuery(GL_TIME_ELAPSED); m_queryPending[querySlot] = true; }
    return true;
}
}  // namespace box
