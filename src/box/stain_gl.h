#pragma once
#include "box/floor_film.h"
#include "box/stain.h"
#include "gfx/shader.h"

namespace box {

// 湿痕的累积纹理（T008，tech-spec §4.3）：一张 512² 的 R16F 纹理，每个纹素存液膜厚度（mm）。
//
// 这是「动态纹理」：纹理内容不是从文件读的，而是运行时用 GPU 往里画。做法是把这张纹理挂到 FBO 上当画布，
// 开加法混合（新颜色 + 已有颜色），每块高斯斑点画一个矩形。因为只加不减，湿痕自然只增不减，也不用每帧重画。
//
// 需要 GL 上下文。第一次 apply() 时才创建资源（单元测试里没有 GL）。
class StainGL {
public:
    StainGL() = default;
    ~StainGL();
    StainGL(const StainGL&) = delete;
    StainGL& operator=(const StainGL&) = delete;

    // 把 Stain 排队的斑点画进纹理，并清空队列。调用后绑定的帧缓冲和视口都变了，调用方要自己重新绑定
    void apply(Stain& stain);
    unsigned texture() const { return m_tex; }
    // T025：箱底液膜流动网格的水深（mm）上传成一张 N×N 的 R32F 纹理；液膜没变就不传
    void uploadFlow(const FloorFilm& film);
    unsigned flowTexture() const { return m_flowTex; }

    static constexpr int kSize = 512;

private:
    bool ensureResources();

    gfx::Shader m_splat;
    unsigned m_tex = 0, m_fbo = 0, m_vao = 0;
    unsigned m_flowTex = 0;
    int m_flowSize = 0;
    unsigned m_flowVersion = ~0u;
    std::vector<float> m_flowBuf;
    unsigned m_generation = 0;
    bool m_tried = false;
};

}  // namespace box
