#pragma once

namespace gfx {

// 离屏帧缓冲（FBO）：一张颜色纹理 + 一个深度缓冲。
//
// 平时画东西都画进「默认帧缓冲」（就是窗口）。FBO 是一张自己申请的画布：先把箱子内部画到这里，
// 再把结果拷贝（blit）到窗口右下角那一格。好处是箱子有自己的分辨率和相机，和骑行画面互不干扰；
// T005 以后还能把这张颜色纹理当作贴图采样（比如做折射）。
//
// 需要 GL 上下文。尺寸和要贴到的格子一致，所以 blit 是 1:1 的，不会拉伸。
class Framebuffer {
public:
    // 颜色格式（T019）：Rgba8 每通道 8 位定点，只能存 0..1；Rgba16f 每通道 16 位浮点（半精度），
    // 能存大于 1 的亮度（HDR），色调映射之前的画面都画进这种画布
    enum class Format { Rgba8, Rgba16f };
    explicit Framebuffer(Format f = Format::Rgba8) : m_format(f) {}
    ~Framebuffer();
    Framebuffer(const Framebuffer&) = delete;
    Framebuffer& operator=(const Framebuffer&) = delete;

    // 确保尺寸为 w×h，变了就重建（窗口改变大小时会发生）。返回是否可用。
    bool ensureSize(int w, int h);
    // 绑定为绘制目标，并把视口设为整张画布
    void bind() const;
    // 恢复默认帧缓冲（读、写都绑回 0，否则之后的截图会读到 FBO）
    static void bindDefault();
    // 把颜色拷贝到默认帧缓冲的 (x, y, w, h) 处（原点在左下）。尺寸不同时线性缩放
    void blitToDefault(int x, int y, int w, int h) const;

    int width() const { return m_w; }
    int height() const { return m_h; }
    unsigned colorTexture() const { return m_color; }

private:
    void destroy();
    Format m_format = Format::Rgba8;
    unsigned m_fbo = 0, m_color = 0, m_depth = 0;
    int m_w = 0, m_h = 0;
};

}  // namespace gfx
