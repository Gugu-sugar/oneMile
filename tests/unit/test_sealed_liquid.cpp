#include <doctest/doctest.h>

#include <cmath>

#include "box/sealed_liquid.h"

using box::SealedLiquid;
using box::SealedLiquidParams;

namespace {
constexpr double kDt = 1.0 / 120.0;
const glm::dvec3 kG(0.0, -9.81, 0.0);

void run(SealedLiquid& s, const SealedLiquidParams& p, const glm::dvec3& g, double seconds) {
    const int n = static_cast<int>(seconds * 120.0 + 0.5);
    for (int i = 0; i < n; ++i) s.step(g, p, kDt);
}
}  // namespace

TEST_CASE("有盖液体（T026）：静止不漏，液面平") {
    SealedLiquidParams p;
    SealedLiquid s;
    s.reset(p);
    CHECK(s.initialVolume() == doctest::Approx(3.14159265 * p.radius * p.radius * p.lidY * p.fill));
    run(s, p, kG, 10.0);
    CHECK(s.leaked() == 0.0);
    CHECK(s.fraction() == 1.0);
    CHECK(glm::length(s.slope()) < 1e-12);
}

TEST_CASE("有盖液体（T026）：倾斜后停在垂直于 g 的位置；液面没到盖子不漏") {
    SealedLiquidParams p;
    p.fill = 0.5;  // 液面离盖子很远
    SealedLiquid s;
    s.reset(p);
    const glm::dvec3 g(3.0, -9.81, -1.0);  // 往 +x、−z 推
    run(s, p, g, 20.0);
    CHECK(s.slope().x == doctest::Approx(3.0 / 9.81).epsilon(1e-3));
    CHECK(s.slope().y == doctest::Approx(-1.0 / 9.81).epsilon(1e-3));
    CHECK(s.leaked() == 0.0);
}

TEST_CASE("有盖液体（T026）：一阶晃动频率 ω² = g·k·tanh(k·h)，k = 1.841/R") {
    SealedLiquidParams p;
    p.fill = 0.5;
    p.damping = 0.0;
    SealedLiquid s;
    s.reset(p);
    // 直接用很小的步长观察：从静止的平面开始给一个恒定水平推力，斜率在 0 和 2·m_eq 之间振荡
    const double w = SealedLiquid::omega(9.81, s.meanDepth(), p.radius);
    double prev = 0.0, firstPeak = -1.0, t = 0.0;
    const double dt = 1.0 / 2400.0;
    for (int i = 0; i < 24000; ++i) {
        s.step(glm::dvec3(0.5, -9.81, 0.0), p, dt);
        t += dt;
        const double m = s.slope().x;
        if (firstPeak < 0.0 && m < prev && t > 0.01) firstPeak = t - dt;  // 第一个峰：半个周期
        prev = m;
    }
    REQUIRE(firstPeak > 0.0);
    CHECK(firstPeak == doctest::Approx(3.14159265 / w).epsilon(0.02));
}

TEST_CASE("有盖液体（T026）：顶到盖子就从开口漏，出流随 √Δh，体积守恒") {
    SealedLiquidParams p;
    p.fill = 0.97;
    p.damping = 1.0;  // 临界阻尼：不晃，直接停到平衡
    p.holeArea = 0.0;
    SealedLiquid s;
    s.reset(p);
    const glm::dvec3 g(4.0, -9.81, 0.0);
    run(s, p, g, 5.0);  // 不漏，先停到平衡
    REQUIRE(s.leaked() == 0.0);
    const double dh = s.surfaceAt(p.hole) - p.lidY;
    REQUIRE(dh > 0.0);
    // 打开孔，走一小步：漏的量 ≈ C_d·A·√(2|g|Δh)·dt
    p.holeArea = 5e-6;
    const double dt = 1e-4;
    s.step(g, p, dt);
    const double expect = p.cd * p.holeArea * std::sqrt(2.0 * glm::length(g) * dh) * dt;
    CHECK(s.leaked() == doctest::Approx(expect).epsilon(0.01));
    REQUIRE(s.leaks().size() == 1);
    CHECK(s.leaks()[0].at.x == doctest::Approx(p.hole.x));
    // 继续漏：剩下的 + 漏掉的 = 开始的；漏到液面刚好碰到盖子就停
    run(s, p, g, 30.0);
    CHECK(s.volume() + s.leaked() == doctest::Approx(s.initialVolume()).epsilon(1e-12));
    CHECK(s.gapAtOpening(p) >= -1e-4);
    const double leaked = s.leaked();
    run(s, p, g, 5.0);
    CHECK(s.leaked() == doctest::Approx(leaked).epsilon(1e-3));
}

TEST_CASE("有盖液体（T026）：盖缝开口取液面最高的那一点") {
    SealedLiquidParams p;
    p.rimGap = true;
    p.fill = 0.9;
    p.damping = 1.0;
    p.holeArea = 2e-6;
    SealedLiquid s;
    s.reset(p);
    run(s, p, glm::dvec3(0.0, -9.81, -5.0), 5.0);  // 往 −z 推（急刹，车头方向）
    REQUIRE(s.leaked() > 0.0);
    REQUIRE_FALSE(s.leaks().empty());
    const glm::dvec2 at = s.leaks().back().at;
    CHECK(at.y == doctest::Approx(-p.radius).epsilon(1e-6));
    CHECK(std::abs(at.x) < 1e-9);
    CHECK(s.leaks().back().speed > 0.0);
}

TEST_CASE("有盖液体（T026 修订）：密封门槛 crackHead 挡住轻晃，急刹才漏") {
    SealedLiquidParams p;
    p.radius = 0.048;
    p.lidY = 0.062;
    p.fill = 0.72;
    p.rimGap = true;
    p.holeArea = 15e-6;
    p.crackHead = 0.015;  // 15 mm 密封门槛
    SealedLiquid s;
    s.reset(p);
    // 温和起步 / 轻刹（2.5 m/s²）：不应漏
    run(s, p, glm::dvec3(0.0, -9.81, 2.5), 3.0);
    CHECK(s.leaked() == 0.0);
    // 急刹（9 m/s²）：顶开盖缝渗漏，且体积守恒
    run(s, p, glm::dvec3(0.0, -9.81, -9.0), 1.5);
    CHECK(s.leaked() > 0.0);
    CHECK(s.volume() + s.leaked() == doctest::Approx(s.initialVolume()).epsilon(1e-12));
}
