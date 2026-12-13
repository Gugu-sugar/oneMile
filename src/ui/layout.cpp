#include "ui/layout.h"

#include <algorithm>
#include <cmath>

namespace ui {
namespace { constexpr LayoutParams kSettle{.46, .46, 4}; }  // D107：开箱时手机仍保持横屏比例

Layout computeLayout(int W, int H, LayoutMode mode, const LayoutParams& p) {
    Layout L;
    if (W <= 0 || H <= 0) return L;  // 最小化：什么都不画
    const LayoutParams s = mode == LayoutMode::Settle ? LayoutParams{kSettle.rightFrac, kSettle.phoneFrac, p.gap} : p;
    const int gap = std::clamp(s.gap, 0, 64);
    // 右栏宽度：按比例取整，并保证左右两边都至少有 1 像素
    int rightW = static_cast<int>(std::lround(W * std::clamp(s.rightFrac, 0.0, 1.0)));
    rightW = std::clamp(rightW, 1, std::max(1, W - gap - 1));
    const int leftW = std::max(0, W - rightW - gap);
    L.ride = {0, 0, leftW, H};

    // 右栏上下两格：手机在上（y 大），保温箱在下
    const int rightX = W - rightW;
    int phoneH = static_cast<int>(std::lround(H * std::clamp(s.phoneFrac, 0.0, 1.0)));
    phoneH = std::clamp(phoneH, 0, std::max(0, H - gap));
    const int boxH = std::max(0, H - phoneH - gap);
    L.box = {rightX, 0, rightW, boxH};
    L.phone = {rightX, H - phoneH, rightW, phoneH};
    return L;
}

// 只插值两条公共边，统一取整，避免三块矩形分别舍入造成的 1 px 跳缝。
Layout computeSettleLayout(float t, int W, int H, const LayoutParams& p) {
    const double u = std::clamp(t, 0.f, 1.f);
    const auto end = kSettle;
    return computeLayout(W, H, LayoutMode::Split, {
        std::lerp(p.rightFrac, end.rightFrac, u), std::lerp(p.phoneFrac, end.phoneFrac, u), p.gap});
}

}  // namespace ui
