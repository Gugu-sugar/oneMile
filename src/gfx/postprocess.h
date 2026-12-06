#pragma once
#include <glm/glm.hpp>

#include "gfx/framebuffer.h"
#include "gfx/shader.h"

namespace gfx {

// T019：HDR 画布 + 色调映射（后处理的第一步，W5 的泛光也接在这里）。
//
// 以前每一格画面直接画进窗口（8 位，亮度超过 1 就被截断）。现在：
//   begin(w, h)        —— 绑定一张 w×h 的 RGBA16F 画布（亮度可以 > 1），清空颜色和深度，视口设为整张画布
//   …照常画 3D 场景，着色器输出线性的 HDR 亮度…
//   resolveTo(x,y,w,h) —— 回到窗口，在 (x, y, w, h) 那一格画一个全屏三角形：采样画布 → 曝光 → 色调曲线 → sRGB 编码
// 之后 ImGui 照常画在窗口上，不经过色调映射（界面的颜色不该被「曝光」影响）。截图读的也是窗口，就是人眼看到的。
//
// 参数在 tuning：post.exposure（曝光）、post.tonemap（0 不映射、1 Reinhard、2 ACES）。
// 需要 GL 上下文（第一次 begin 时懒加载）；构造时只登记 tuning，单元测试里也能构造。
class PostProcess {
public:
    PostProcess();
    ~PostProcess();
    PostProcess(const PostProcess&) = delete;
    PostProcess& operator=(const PostProcess&) = delete;

    // clearLinear：画布的清屏颜色（线性）。返回 false 时画布不可用（尺寸为 0 或 FBO 不完整），调用方应跳过这一格
    bool begin(int w, int h, const glm::vec3& clearLinear = glm::vec3(0.0f));
    // T021：中途画了别的帧缓冲（阴影图）之后回到画布继续画：重新绑定、视口设回整张画布，不清屏
    void rebind() const { m_hdr.bind(); }
    void resolveTo(int x, int y, int w, int h);

private:
    Framebuffer m_hdr{Framebuffer::Format::Rgba16f};
    Shader m_tonemap;
    unsigned m_vao = 0;
    bool m_glTried = false;
};

}  // namespace gfx
