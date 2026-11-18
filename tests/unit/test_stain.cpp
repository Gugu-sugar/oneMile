#include <doctest/doctest.h>

#include <cmath>

#include "box/stain.h"

using box::SpillWarning;
using box::SpillWarningParams;
using box::Stain;
using box::StainParams;

namespace {
constexpr double kHalf = 0.2, kKeepOut = 0.086, kFall = 0.061;
const glm::dvec3 kRest(0.0, -9.81, 0.0);

box::SoupSwe::SpillEvent spill(glm::dvec2 pos, double volume, double speed = 0.1) {
    box::SoupSwe::SpillEvent e;
    e.pos = pos;
    e.dir = glm::dvec2(1.0, 0.0);
    e.volume = volume;
    e.speed = speed;
    return e;
}
Stain makeStain() {
    Stain s;
    s.reset(kHalf, kKeepOut, kFall);
    return s;
}
}  // namespace

TEST_CASE("湿痕落点：静止时沿径向落在碗脚外") {
    const auto l = Stain::landing({0.08, 0.0}, 0.2, kRest, kFall, kHalf, kKeepOut);
    const double t = std::sqrt(2.0 * kFall / 9.81);
    CHECK(l.pos.x == doctest::Approx(0.08 + 0.2 * t));
    CHECK(l.pos.y == doctest::Approx(0.0));
}

TEST_CASE("湿痕落点：刹车时往前（-z）飘，左转时往右（+x）飘") {
    const glm::dvec2 rim(0.0, -0.08);
    const auto still = Stain::landing(rim, 0.1, kRest, kFall, kHalf, 0.0);
    const auto brake = Stain::landing(rim, 0.1, {0.0, -9.81, -5.0}, kFall, kHalf, 0.0);
    CHECK(brake.pos.y < still.pos.y);
    const auto left = Stain::landing(rim, 0.1, {4.0, -9.81, 0.0}, kFall, kHalf, 0.0);
    CHECK(left.pos.x > still.pos.x);
}

TEST_CASE("湿痕落点：不进碗脚、不穿箱壁") {
    const auto in = Stain::landing({0.01, 0.0}, 0.0, kRest, kFall, kHalf, kKeepOut);
    CHECK(glm::length(in.pos) == doctest::Approx(kKeepOut));
    const auto out = Stain::landing({0.08, 0.0}, 50.0, kRest, kFall, kHalf, kKeepOut);
    CHECK(out.pos.x == doctest::Approx(kHalf));
}

TEST_CASE("湿痕体积守恒：统计网格里的量等于洒下来的量") {
    Stain s = makeStain();
    const StainParams p;
    for (int i = 0; i < 100; ++i) s.deposit(spill({0.08, 0.0}, 2e-8), kRest, p);
    CHECK(s.volume() == doctest::Approx(2e-6));
    CHECK(s.gridVolume() == doctest::Approx(2e-6).epsilon(0.03));
}

TEST_CASE("湿痕只增不减：体积、面积、峰值都单调") {
    Stain s = makeStain();
    const StainParams p;
    double v = 0, a = 0, w = 0;
    for (int i = 0; i < 200; ++i) {
        const double th = i * 0.13;
        s.deposit(spill({0.08 * std::cos(th), 0.08 * std::sin(th)}, 1e-8), kRest, p);
        CHECK(s.volume() >= v);
        CHECK(s.wetArea() >= a);
        CHECK(s.peak() >= w);
        v = s.volume();
        a = s.wetArea();
        w = s.peak();
    }
    CHECK(a > 0.0);
}

TEST_CASE("湿痕重心在洒出的那一侧") {
    Stain s = makeStain();
    s.deposit(spill({0.0, -0.08}, 1e-6), {0.0, -9.81, -5.0}, StainParams{});
    CHECK(s.centroid().y < -0.08);
    CHECK(std::abs(s.centroid().x) < 1e-9);
}

TEST_CASE("湿痕复位：清空统计和队列，并换一代") {
    Stain s = makeStain();
    s.deposit(spill({0.08, 0.0}, 1e-6), kRest, StainParams{});
    REQUIRE(!s.pending().empty());
    const unsigned gen = s.generation();
    s.reset(kHalf, kKeepOut, kFall);
    CHECK(s.volume() == 0.0);
    CHECK(s.wetArea() == 0.0);
    CHECK(s.peak() == 0.0);
    CHECK(s.pending().empty());
    CHECK(s.generation() != gen);
}

TEST_CASE("湿痕队列：同一位置合并成一块，体积不丢") {
    Stain s = makeStain();
    for (int i = 0; i < 1000; ++i) s.deposit(spill({0.08, 0.0}, 1e-9), kRest, StainParams{});
    REQUIRE(s.pending().size() == 1);
    CHECK(s.pending()[0].volume == doctest::Approx(1e-6f).epsilon(1e-3));
    s.clearPending();
    CHECK(s.pending().empty());
    s.deposit(spill({0.08, 0.0}, 1e-9), kRest, StainParams{});
    CHECK(s.pending().size() == 1);  // 清空后合并表也要跟着清干净
}

TEST_CASE("溢出预警：进入危险区报警，退出后解除") {
    SpillWarning w;
    SpillWarningParams p;
    p.hold = 0.1;
    const double dt = 1.0 / 120.0;
    w.update(0.030, p, dt);
    CHECK_FALSE(w.active());
    w.update(0.010, p, dt);
    CHECK(w.active());
    for (int i = 0; i < 60; ++i) w.update(0.030, p, dt);
    CHECK_FALSE(w.active());
}

TEST_CASE("溢出预警：在阈值附近晃动不闪烁（迟滞）") {
    SpillWarning w;
    SpillWarningParams p;  // 阈值 12 mm，迟滞 3 mm
    const double dt = 1.0 / 120.0;
    w.update(0.011, p, dt);
    REQUIRE(w.active());
    // 12–15 mm 之间：已经离开阈值，但没超过迟滞带，等多久都不解除
    for (int i = 0; i < 600; ++i) {
        w.update(0.014, p, dt);
        CHECK(w.active());
    }
}

TEST_CASE("溢出预警：最短持续时间") {
    SpillWarning w;
    SpillWarningParams p;
    p.hold = 0.4;
    const double dt = 1.0 / 120.0;
    w.update(0.005, p, dt);
    for (int i = 0; i < 40; ++i) w.update(0.030, p, dt);  // 0.33 s：还没到
    CHECK(w.active());
    for (int i = 0; i < 12; ++i) w.update(0.030, p, dt);  // 0.43 s：到了
    CHECK_FALSE(w.active());
}

TEST_CASE("溢出预警：边框强度渐入渐出，且与步长无关") {
    SpillWarningParams p;
    p.hold = 0.0;
    SpillWarning a, b;
    for (int i = 0; i < 12; ++i) a.update(0.005, p, 1.0 / 120.0);
    for (int i = 0; i < 24; ++i) b.update(0.005, p, 1.0 / 240.0);
    CHECK(a.level() == doctest::Approx(b.level()));
    CHECK(a.level() > 0.8);
    a.update(0.030, p, 1.0 / 120.0);
    CHECK_FALSE(a.active());
    CHECK(a.level() < a.levelPrev());
    CHECK(a.level() > 0.0);
}
