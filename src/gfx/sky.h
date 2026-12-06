#pragma once
#include <glm/glm.hpp>

#include "gfx/ibl.h"
#include "gfx/shader.h"

namespace gfx {

// T020：天空（顺带解决 F001：以前 sandbox 和 ride_flat 各有一份画天空的代码）。
//
// 两种画法：
//   drawGradient —— T019 以前的「屏幕渐变」：屏幕底部是地平线色、顶部是天顶色，和视线方向无关。
//                   sandbox（2D 俯视，没有 3D 相机）和 ibl.enabled = 0 时用。
//   drawCube     —— 天空盒：程序化天空先烘进一张 cubemap（update），每个像素按视线方向去取。
// update() 同时烘一张不带太阳圆盘的 IBL 源图（太阳已经是直射光），场景拿它去做 Ibl::build。
class Sky {
public:
    // 程序化天空的参数（颜色是 sRGB，亮度是线性），见 shaders/ibl/sky_bake.frag
    struct Params {
        glm::vec3 horizon{0.62f, 0.74f, 0.86f};  // sRGB
        glm::vec3 zenith{0.16f, 0.30f, 0.55f};   // sRGB
        float intensity = 1.0f;
        float blendPow = 0.35f;
        glm::vec3 below{0.05f};      // 地平线以下的亮度（线性）
        float horizonSoft = 0.03f;
        glm::vec3 sunDir{0, 1, 0};   // 指向太阳
        glm::vec3 sunColor{1.0f};    // 线性，未乘强度
        float sunDisk = 30.0f;       // 圆盘亮度倍数
        float sunSizeDeg = 0.8f;     // 圆盘的角半径（度）。真实太阳约 0.27°，画面上放大一点才看得见
        float glow = 0.6f;
        float glowPow = 64.0f;
        int size = 512;              // 天空盒边长
        int iblSize = 256;           // IBL 源图边长
        bool operator==(const Params&) const = default;
    };

    Sky() = default;
    ~Sky();
    Sky(const Sky&) = delete;
    Sky& operator=(const Sky&) = delete;

    // 参数变了就重新烘焙天空盒和 IBL 源图，返回 true（调用方据此重做 IBL）。会改帧缓冲，调用方要绑回画布
    bool update(const Params& p);
    bool ready() const { return m_ready; }
    const CubeMap& iblSource() const { return m_iblSrc; }
    const CubeMap& cube() const { return m_display; }
    double lastBakeMs() const { return m_lastMs; }

    // 天空盒：invViewProj 是 (投影 × 观察) 的逆，eye 是相机位置。关深度测试画，之后的物体都盖在它上面
    void drawCube(const glm::mat4& invViewProj, const glm::vec3& eye);
    // 屏幕渐变（旧画法，sRGB 颜色；intensity 是线性倍数）
    void drawGradient(const glm::vec3& horizon, const glm::vec3& zenith, float vignette, float intensity);

private:
    void initGL();
    Shader m_bake, m_skybox, m_gradient;
    CubeMap m_display, m_iblSrc;
    Params m_baked;
    bool m_glTried = false, m_ready = false;
    unsigned m_vao = 0;
    unsigned m_bakedProgram = 0;  // 烘焙时 sky_bake 的程序号：热重载后会变，变了要重烘
    double m_lastMs = 0.0;
};

}  // namespace gfx
