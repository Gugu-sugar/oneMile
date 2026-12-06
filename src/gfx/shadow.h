#pragma once
#include <glm/glm.hpp>

namespace gfx {

class Shader;

// T021：阴影图（shadow mapping）。原理见 docs/algorithms/shadow-mapping.md。
//
// 两遍渲染：
//   ① 阴影 pass：把相机放到光源处（方向光用正交投影），只画深度，存进一张深度纹理 = 「阴影图」。
//      它记录的是：从光源看过去，每个方向上**最近的**那个表面离光源多远（就是课上的 Z-buffer）。
//   ② 主 pass：每个像素把自己的世界坐标也换算到光源的视角，得到 (u, v, 深度)。
//      深度 > 阴影图在 (u, v) 处记录的深度 → 光到达自己之前已经被别的东西挡住了 → 在影子里。
//
// 这张纹理开了「深度比较」模式：着色器里用 sampler2DShadow 采样，传入 (u, v, 自己的深度)，
// 硬件直接返回比较结果（0 = 在影子里，1 = 受光）；再配上线性过滤，硬件会对相邻 2×2 个纹素各比较一次、
// 按双线性权重混合，影子边缘就不是一格一格的锯齿（硬件 PCF）。

// 着色器里阴影图固定绑在这个纹理单元（shaders/common/shadow.glsl 的 layout(binding = 5)）
constexpr int kShadowTextureUnit = 5;

// 方向光的 light-space 矩阵和换算着色器参数要用的量
struct ShadowFrustum {
    glm::mat4 viewProj{1.0f};   // 世界 → 光的裁剪空间（正交，w 恒为 1）
    float texelWorld = 0.0f;    // 一个纹素在世界里多宽 m（= 2·radius / mapSize）
    float depthRange = 1.0f;    // 正交投影的深度范围 m（near 到 far）：把「偏移多少米」换算成深度值用
};

// 方向光的正交投影：覆盖以 center 为中心、半宽 radius 的正方形（在光的视角里看），
// 深度方向往光源那边留 depthBack 米、往背光那边留 depthFront 米。
//   lightDir：指向光源的单位向量（世界坐标）
// **按纹素对齐**：先把 center 变到光空间，x、y 取整到纹素大小的整数倍，再搭投影。
// 这样相机（也就是 center）怎么挪，阴影图的网格都钉在世界里不动：同一个世界点总落在纹素里的同一个位置，
// 影子的锯齿边缘就不会随着骑车一闪一闪（不对齐时每帧的舍入不同，边缘会「爬」）。
// 纯函数，不需要 GL，有单元测试（tests/unit/test_shadow.cpp）。
ShadowFrustum directionalShadow(const glm::vec3& lightDir, const glm::vec3& center, float radius, int mapSize,
                                float depthBack, float depthFront);

// 一张阴影图：DEPTH_COMPONENT32F 纹理 + 只挂深度附件的 FBO。需要 GL 上下文。
class ShadowMap {
public:
    ShadowMap() = default;
    ~ShadowMap();
    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;

    // 确保尺寸为 size × size（变了就重建），绑定为绘制目标，视口设为整张图，清空深度。返回是否可用
    bool begin(int size);
    unsigned texture() const { return m_tex; }
    int size() const { return m_size; }

private:
    void destroy();
    unsigned m_fbo = 0, m_tex = 0;
    int m_size = 0;
};

// 着色器里阴影相关的参数（shaders/common/shadow.glsl 的 uniform）
struct ShadowUniforms {
    bool on = false;           // false：着色器不采样，sunShadow() 恒为 1
    glm::mat4 viewProj{1.0f};
    float texelWorld = 0.0f;   // 纹素宽 m
    float normalOffset = 1.5f; // 法线偏移：沿法线外推几个纹素
    float biasDepth = 0.0f;    // 深度偏移（已换算成 [0,1] 深度值）
    float pcf = 1.0f;          // PCF 的采样间距（纹素）
};
// 设置 uniform（调用前 sh.use()）。阴影 pass 里 passDepthOnly = true：片元着色器直接返回，只写深度
void setShadowUniforms(Shader& sh, const ShadowUniforms& u, bool passDepthOnly);
// 把阴影图绑到 kShadowTextureUnit。tex = 0（阴影 pass 里、或者关了阴影）时绑一张 1×1 的占位深度纹理：
// 着色器声明了 sampler2DShadow，这个单元上就必须是一张开了比较模式的深度纹理，空着驱动会报「未定义行为」
void bindShadowTexture(unsigned tex);

}  // namespace gfx
