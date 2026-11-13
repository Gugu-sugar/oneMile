#include <doctest/doctest.h>

#include <algorithm>

#include "ui/layout.h"

using ui::computeLayout;
using ui::LayoutMode;
using ui::LayoutParams;
using ui::Rect;

namespace {
bool overlap(const Rect& a, const Rect& b) {
    if (a.empty() || b.empty()) return false;
    return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}
bool inside(const Rect& r, int W, int H) { return r.x >= 0 && r.y >= 0 && r.x + r.w <= W && r.y + r.h <= H; }
}  // namespace

TEST_CASE("布局：三栏互不重叠、都在窗口内、按比例分配（A2/A4）") {
    const LayoutParams p;  // 右栏 1/4，手机占右栏一半，缝隙 4 px
    // 几种常见窗口尺寸，包括竖长和很宽的
    const int sizes[][2] = {{1600, 900}, {1280, 720}, {1920, 1080}, {800, 1000}, {2560, 600}, {333, 217}};
    for (const auto& s : sizes) {
        const int W = s[0], H = s[1];
        CAPTURE(W);
        CAPTURE(H);
        const auto L = computeLayout(W, H, LayoutMode::Split, p);
        CHECK_FALSE(L.ride.empty());
        CHECK_FALSE(L.phone.empty());
        CHECK_FALSE(L.box.empty());
        CHECK(inside(L.ride, W, H));
        CHECK(inside(L.phone, W, H));
        CHECK(inside(L.box, W, H));
        CHECK_FALSE(overlap(L.ride, L.phone));
        CHECK_FALSE(overlap(L.ride, L.box));
        CHECK_FALSE(overlap(L.phone, L.box));
        // 骑行画面在左、占满整个高度；右栏紧贴右边缘；手机在上、保温箱在下
        CHECK(L.ride.x == 0);
        CHECK(L.ride.h == H);
        CHECK(L.phone.x + L.phone.w == W);
        CHECK(L.box.x + L.box.w == W);
        CHECK(L.phone.y + L.phone.h == H);
        CHECK(L.box.y == 0);
        CHECK(L.phone.y > L.box.y);
        // 面积 = 窗口 − 缝隙：没有浪费也没有越界
        CHECK(L.ride.w + p.gap + L.box.w == W);
        CHECK(L.box.h + p.gap + L.phone.h == H);
        // 右栏宽约 1/4（取整误差 ≤ 1 像素）
        CHECK(std::abs(L.box.w - W / 4.0) <= 1.0);
    }
}

TEST_CASE("布局：宽高比按各自区域算，窗口变形时不拉伸（A4）") {
    const LayoutParams p;
    const auto a = computeLayout(1600, 900, LayoutMode::Split, p);
    const auto b = computeLayout(1600, 450, LayoutMode::Split, p);  // 窗口高度减半
    // 骑行区域：宽不变、高减半 → 宽高比翻倍；投影矩阵用它，画面就不会被压扁
    CHECK(b.ride.aspect() == doctest::Approx(2.0 * a.ride.aspect()).epsilon(0.01));
    CHECK(a.ride.aspect() == doctest::Approx(static_cast<float>(a.ride.w) / 900.0f));
    // 保温箱 FBO 与格子同尺寸
    CHECK(a.box.aspect() == doctest::Approx(static_cast<float>(a.box.w) / a.box.h));
}

TEST_CASE("布局：极端尺寸") {
    const LayoutParams p;
    // 最小化：窗口为 0，三块都为空，调用方据此跳过渲染
    const auto z = computeLayout(0, 0, LayoutMode::Split, p);
    CHECK(z.ride.empty());
    CHECK(z.phone.empty());
    CHECK(z.box.empty());
    // 极小窗口：不出现负宽高
    const auto t = computeLayout(3, 3, LayoutMode::Split, p);
    for (const Rect& r : {t.ride, t.phone, t.box}) {
        CHECK(r.w >= 0);
        CHECK(r.h >= 0);
        CHECK(inside(r, 3, 3));
    }
    // ImGui 换算：原点在左上
    const auto L = computeLayout(1600, 900, LayoutMode::Split, p);
    CHECK(L.phone.toTopLeftY(900) == 0);
    CHECK(L.box.toTopLeftY(900) == 900 - L.box.h);
}
