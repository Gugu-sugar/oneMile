#include <doctest/doctest.h>

#include <algorithm>

#include "ui/layout.h"
#include "gfx/camera.h"
#include "core/cli.h"
#include "core/tuning.h"
#include "ui/debug_panels.h"

#include <imgui.h>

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

TEST_CASE("T027a 调节右栏不会使车和消失点偏离左窗中线") {
    gfx::Camera cam;
    cam.eye = {0, 2.4f, 5};
    cam.target = {0, 1, -3};
    for (int width : {1280, 1600, 1920}) {
        const int h = width * 9 / 16;
        for (double frac : {0.1, 0.25, 0.403, 0.6}) {
            const auto r = computeLayout(width, h, LayoutMode::Split, {frac, 0.5, 4}).ride;
            const auto vp = cam.proj(r.aspect()) * cam.view();
            // w=1 是车上的点，w=0 是道路方向（透视除法得到消失点）。
            for (auto p : {glm::vec4(0, 1, 0, 1), glm::vec4(0, 0, -1, 0)}) {
                const auto clip = vp * p;
                REQUIRE(clip.w > 0);
                CHECK(std::abs(clip.x / clip.w * r.w * 0.5f) < 0.01f);
            }
        }
    }
}

TEST_CASE("T027a 只恢复构图，不丢失其他面板的编辑") {
    core::Tuning t;
    std::string err;
    REQUIRE(t.loadFromString(R"({"cam":{"distance":{"value":4.5,"_owner":"human"}}})", err));
    t.def("layout.gap", 4, 0, 32, "");
    t.def("other.x", 1, 0, 2, "");
    for (auto& [key, e] : t.entries()) {
        e.value[0] += 1;
        t.markEdited(key);
    }
    t.revertEdit("cam.distance");
    t.revertEdit("layout.gap");
    CHECK(t.dirty());
    CHECK(t.f("other.x") == 2);
    CHECK(t.f("cam.distance") == 4.5);
    CHECK(t.entries().at("cam.distance").humanOwned);
    CHECK(t.f("layout.gap") == 4);
    REQUIRE(t.save());
    CHECK_FALSE(t.entries().at("layout.gap").humanOwned);
    t.entries().at("other.x").value[0] = 0;
    t.markEdited("other.x");
    t.revertEdit("other.x");
    CHECK(t.f("other.x") == 2);
    CHECK_FALSE(t.dirty());
}

TEST_CASE("T027a 构图模式在真实 ImGui 帧内拖动两条分隔线，含高 DPI 和临时覆盖") {
    core::CliArgs args;
    std::string err;
    const char* argv[] = {"delivery", "--scene", "city", "--framing"};
    REQUIRE(core::parseCli(4, argv, args, err));
    CHECK(args.framing);
    CHECK_FALSE(args.playtest);

    auto& t = core::Tuning::instance();
    struct Restore {
        core::Tuning original;
        ~Restore() {
            ImGui::DestroyContext();
            core::Tuning::instance() = std::move(original);
        }
    } restore{t};
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = {800, 450};
    io.DisplayFramebufferScale = {2, 2};
    io.Fonts->Build();
    t.clear();
    t.def("layout.right_frac", 0.25, 0.1, 0.6, "");
    t.def("layout.phone_frac", 0.5, 0.1, 0.9, "");
    t.def("layout.gap", 4, 0, 32, "");
    for (auto key : {"distance", "height", "look_height", "look_ahead", "fov", "yaw_tau", "height_tau"})
        t.def(std::string("cam.") + key, 1, 0, 10, "");
    bool open = true;
    auto frame = [&](float x, float y, bool down) {
        io.AddMousePosEvent(x, y);
        io.AddMouseButtonEvent(0, down);
        ImGui::NewFrame();
        const auto l = computeLayout(1600, 900, LayoutMode::Split,
            {t.f("layout.right_frac"), t.f("layout.phone_frac"), 4});
        ui::drawTuningPanel(&open, false, &l);
        ImGui::Render();
    };
    auto drag = [&](float x, float y, float dx, float dy) {
        frame(x, y, false);
        frame(x, y, true);
        frame(x + dx, y + dy, true);
        frame(x + dx, y + dy, false);
    };
    frame(0, 0, false);
    drag(599, 200, -80, 0);
    CHECK(t.f("layout.right_frac") == doctest::Approx(0.35));
    drag(700, 226, 0, 45);
    CHECK(t.f("layout.phone_frac") == doctest::Approx(0.6));
    t.setOverride("layout.right_frac", 0.35);
    drag(519, 200, -100, 0);
    CHECK(t.entries().at("layout.right_frac").value[0] == doctest::Approx(0.35));
    open = false;
    drag(700, 271, 0, -45);
    CHECK(t.f("layout.phone_frac") == doctest::Approx(0.6));
}

TEST_CASE("T027b 三窗共用分隔线，骑行与开箱端点一致") {
    for (int w : {1280,1600,1920}) for (LayoutParams p : {LayoutParams{.3815,.382,4}, {.16,.7,0}, {.52,.25,12}}) {
        const int h = w*9/16;
        for (int i=0; i<=100; ++i) {
            const auto L = ui::computeSettleLayout(i*.01f,w,h,p);
            CHECK(L.ride.w + p.gap == L.box.x);
            CHECK(L.phone.x == L.box.x);
            CHECK(L.box.y + L.box.h + p.gap == L.phone.y);
            CHECK(L.phone.y + L.phone.h == h);
            CHECK(L.box.w + L.box.x == w);
            CHECK_FALSE((L.ride.empty() || L.box.empty() || L.phone.empty()));
            if (i == 0 || i == 100) {
                const auto ref = computeLayout(w,h,i ? LayoutMode::Settle : LayoutMode::Split,p);
                CHECK(L.ride.w == ref.ride.w);
                CHECK(L.phone.h == ref.phone.h);
            }
        }
    }
}
