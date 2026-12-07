#pragma once
#include <functional>
#include <glm/glm.hpp>
#include "box/splash.h"
#include "gfx/shader.h"

namespace box {
// A+：高度场和粒子共用深度/厚度/液体合成。中途捕获当前 HDR FBO，结束恢复它。
// GL 资源懒加载；析构时上下文仍由 BoxScene 生命周期保证有效。
class FluidSurfaceGL {
public:
    ~FluidSurfaceGL();
    FluidSurfaceGL() = default;
    FluidSurfaceGL(const FluidSurfaceGL&) = delete;
    FluidSurfaceGL& operator=(const FluidSurfaceGL&) = delete;
    bool render(const Splash& splash, const SplashWorld& world, double alpha,
                const glm::mat4& view, const glm::mat4& proj, int w, int h,
                float clarity, const glm::vec3& color, float roughness, float radiusScale,
                int iterations, float filterRadius,
                const std::function<void(gfx::Shader&)>& soup,
                const std::function<void(gfx::Shader&)>& lights);
private:
    bool ensure(int w, int h);
    void destroyTargets();
    gfx::Shader m_particle, m_soup, m_filter, m_composite;
    unsigned m_fbo[5]{}, m_tex[5]{}, m_depth[2]{};
    unsigned m_vao = 0, m_vbo = 0, m_empty = 0;
    unsigned m_queries[4]{};
    bool m_queryPending[4]{};
    unsigned m_frame = 0, m_gpuSamples = 0;
    double m_gpuMs = 0.0, m_gpuMaxMs = 0.0;
    void collectQuery(int slot, bool wait);
    int m_w = 0, m_h = 0;
    bool m_tried = false;
};
}  // namespace box
