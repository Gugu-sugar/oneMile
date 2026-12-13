#pragma once

namespace ui {

// 窗口里的一块矩形区域，单位是帧缓冲像素。
// 原点在**左下角**，y 向上，和 glViewport / glBlitFramebuffer 的约定一致。
// ImGui 的原点在左上角，换算见 toTopLeftY()。
struct Rect {
    int x = 0, y = 0, w = 0, h = 0;

    bool empty() const { return w <= 0 || h <= 0; }
    // 宽高比。投影矩阵必须用「这块区域」的宽高比，而不是整个窗口的，否则画面会被拉伸
    float aspect() const { return h > 0 ? static_cast<float>(w) / static_cast<float>(h) : 1.0f; }
    // 这块区域上边缘在「原点在左上」坐标系里的 y（给 ImGui 定位窗口用）
    int toTopLeftY(int windowHeight) const { return windowHeight - (y + h); }
};

// 画面布局模式。骑行与开箱共用三窗，只改变分隔线位置。
enum class LayoutMode {
    Split,   // 左：骑行主画面；右栏上：手机面板；右栏下：保温箱
    Settle,  // D107：结算展示（右栏宽与手机格高分别占窗口的 46%）
};

struct LayoutParams {
    double rightFrac = 0.25;  // 右栏占窗口宽度的比例（layout.right_frac）
    double phoneFrac = 0.5;   // 手机面板占右栏高度的比例（layout.phone_frac）
    int gap = 4;              // 各块之间的缝隙（像素，layout.gap）
};

struct Layout {
    Rect ride;   // 骑行主画面
    Rect phone;  // 手机面板
    Rect box;    // 保温箱
};

// 给定窗口（帧缓冲）尺寸和模式，算出三块区域。纯函数，没有 GL 调用，可以单元测试。
// 保证：三块互不重叠、都在窗口内；窗口为 0（最小化）时三块都为空。
Layout computeLayout(int windowWidth, int windowHeight, LayoutMode mode, const LayoutParams& params);

// T027：在 Split 和 Settle 之间按 t（0 = Split，1 = Settle）线性插值。
// 三窗共用分隔线，间距保持原值。
// t 被 clamp 到 [0, 1]。
Layout computeSettleLayout(float t, int windowWidth, int windowHeight, const LayoutParams& params);

}  // namespace ui
