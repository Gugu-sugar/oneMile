#include <doctest/doctest.h>

#include <cmath>
#include <cstdint>

#include "box/soup.h"

using box::BowlShape;
using box::Soup;
using box::SoupParams;

namespace {
constexpr double kDt = 1.0 / 120.0;
const glm::dvec3 kStill(0.0, -9.81, 0.0);

void run(Soup& s, const glm::dvec3& g, const BowlShape& b, const SoupParams& p, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) s.step(g, b, p, kDt);
}
}  // namespace

TEST_CASE("汤：体积公式与数值积分一致，与倾斜无关") {
    const BowlShape b;
    // 平面 y = m·x + c 与抛物面之间的体积，网格数值积分
    const double m = 0.3, c = 0.015, L = 0.12;
    const int n = 600;
    const double h = 2 * L / n;
    double v = 0;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            const double x = -L + (i + 0.5) * h, z = -L + (j + 0.5) * h;
            const double t = m * x + c - b.a() * (x * x + z * z);
            if (t > 0) v += t * h * h;
        }
    const double d = c + m * m / (4 * b.a());
    CHECK(Soup::volumeOf(d, b) == doctest::Approx(v).epsilon(0.005));
    // 装满到碗沿：d = D
    CHECK(Soup::volumeOf(b.depth, b) == doctest::Approx(b.fullVolume()));
}

TEST_CASE("汤：静止不洒；一阶频率量级正确") {
    const BowlShape b;
    const SoupParams p;
    Soup s;
    s.reset(b, p);
    const double v0 = s.volume(b);
    CHECK(v0 > 0);
    run(s, kStill, b, p, 5.0);
    CHECK(s.volume(b) == v0);
    CHECK(s.state().slope.x == 0.0);
    const double w = Soup::sloshOmega(s.state().d, 9.81, b, 1.0);
    MESSAGE("一阶晃动频率 " << w / (2 * 3.14159265) << " Hz");
    CHECK(w / (2 * 3.14159265) > 1.0);  // 碗里的汤约 1–3 Hz
    CHECK(w / (2 * 3.14159265) < 3.0);
}

TEST_CASE("汤：持续加速时汤面朝正确方向倾斜并稳定在 m*（A1）") {
    const BowlShape b;
    SoupParams p;
    p.fill = 0.3;  // 低一点，保证这个加速度下不洒，只看方向
    Soup s;
    s.reset(b, p);
    // 向前加速 2 m/s²：箱子加速度朝 -z，g_eff = (0, -9.81, +2)，汤往后（+z）涌 → 后边高，m_z > 0
    const glm::dvec3 g(0.0, -9.81, 2.0);
    run(s, g, b, p, 8.0);
    CHECK(s.state().slope.y == doctest::Approx(2.0 / 9.81).epsilon(0.01));
    CHECK(s.state().slope.x == doctest::Approx(0.0));
    CHECK(s.fraction(b) == doctest::Approx(1.0));
    // 左转（箱子不倾斜）：g_eff 向右 → 右边高，mₓ > 0
    Soup t;
    t.reset(b, p);
    run(t, glm::dvec3(2.0, -9.81, 0.0), b, p, 8.0);
    CHECK(t.state().slope.x > 0.15);
}

TEST_CASE("汤：外力撤掉后会回摆，并逐渐静止（A1）") {
    const BowlShape b;
    SoupParams p;
    p.fill = 0.3;
    Soup s;
    s.reset(b, p);
    run(s, glm::dvec3(0.0, -9.81, 2.0), b, p, 3.0);  // 先倾斜到 m_z ≈ 0.2
    // 撤掉（刹停后静止）：应先冲过 0（回摆），再衰减
    double minZ = 1e9;
    for (int i = 0; i < 120; ++i) {
        s.step(kStill, b, p, kDt);
        minZ = std::min(minZ, s.state().slope.y);
    }
    CHECK(minZ < -0.05);  // 回摆到另一侧
    run(s, kStill, b, p, 10.0);
    CHECK(std::abs(s.state().slope.y) < 0.005);  // 静止
}

TEST_CASE("汤：倾斜过大时洒出，比碗沿还陡时全部洒光") {
    const BowlShape b;
    const SoupParams p;
    Soup s;
    s.reset(b, p);
    run(s, glm::dvec3(0.0, -9.81, 7.0), b, p, 1.0);  // 急刹量级
    CHECK(s.fraction(b) < 0.9);
    Soup t;
    t.reset(b, p);
    run(t, glm::dvec3(0.0, -2.0, 9.0), b, p, 3.0);  // 斜率 4.5 > 碗沿坡度 2aR ≈ 1.375：整碗往外流
    CHECK(t.fraction(b) < 0.01);
}

TEST_CASE("汤：任意输入下体积只减不增、不为负、无 NaN（A3）") {
    const BowlShape b;
    const SoupParams p;
    Soup s;
    s.reset(b, p);
    uint32_t seed = 12345;  // 测试里自带的 LCG，可复现
    auto rnd = [&] {
        seed = seed * 1664525u + 1013904223u;
        return (seed >> 8) / 16777216.0 * 2.0 - 1.0;
    };
    double prev = s.volume(b);
    bool ok = true;
    for (int i = 0; i < 120 * 60; ++i) {
        const glm::dvec3 g(6.0 * rnd(), -9.81 + 5.0 * rnd(), 6.0 * rnd());
        s.step(g, b, p, kDt);
        const double v = s.volume(b);
        if (!(v <= prev + 1e-15) || v < 0 || std::isnan(v) || std::isnan(s.state().slope.x)) ok = false;
        prev = v;
    }
    CHECK(ok);
}
