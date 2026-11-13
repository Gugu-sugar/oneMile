#include "ui/layout.h"

#include <algorithm>
#include <cmath>

namespace ui {

Layout computeLayout(int W, int H, LayoutMode mode, const LayoutParams& p) {
    Layout L;
    if (W <= 0 || H <= 0) return L;  // 最小化：什么都不画
    switch (mode) {
        case LayoutMode::Split: {
            const int gap = std::clamp(p.gap, 0, 64);
            // 右栏宽度：按比例取整，并保证左右两边都至少有 1 像素
            int rightW = static_cast<int>(std::lround(W * std::clamp(p.rightFrac, 0.0, 1.0)));
            rightW = std::clamp(rightW, 1, std::max(1, W - gap - 1));
            const int leftW = std::max(0, W - rightW - gap);
            L.ride = {0, 0, leftW, H};

            // 右栏上下两格：手机在上（y 大），保温箱在下
            const int rightX = W - rightW;
            int phoneH = static_cast<int>(std::lround(H * std::clamp(p.phoneFrac, 0.0, 1.0)));
            phoneH = std::clamp(phoneH, 0, std::max(0, H - gap));
            const int boxH = std::max(0, H - phoneH - gap);
            L.box = {rightX, 0, rightW, boxH};
            L.phone = {rightX, H - phoneH, rightW, phoneH};
            break;
        }
    }
    return L;
}

}  // namespace ui
