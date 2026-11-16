#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "box/soup_surface.h"
#include "box/soup_swe.h"

using box::BowlShape;
using box::SoupParams;
using box::SoupSwe;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kPi = 3.14159265358979323846;
const glm::dvec3 kStill(0.0, -9.81, 0.0);

void run(SoupSwe& s, const glm::dvec3& g, const SoupParams& p, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) s.step(g, p, kDt);
}
bool allFinite(const SoupSwe& s) {
    for (const double h : s.depths())
        if (!(h >= 0.0) || !std::isfinite(h)) return false;
    return std::isfinite(s.volume());
}
// 一次「过坑」：箱子先被往上顶（变重），再下落（接近失重），再落地（变重）。返回 t 时刻的竖直加速度
double bumpAccel(double t, double amp, double period) {
    return (t >= 0.0 && t < period) ? amp * std::sin(2.0 * kPi * t / period) : 0.0;
}
}  // namespace

TEST_CASE("浅水汤：初始体积接近解析值；静止时一动不动（A1）") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    // 解析值 π d²/(2a)；碗沿在方格上是锯齿形，允许 2% 的离散误差
    const double exact = kPi * std::pow(p.fill * b.depth, 2) / (2.0 * b.a());
    CHECK(s.initialVolume() == doctest::Approx(exact).epsilon(0.02));
    const std::vector<double> h0 = s.depths();
    run(s, kStill, p, 10.0);
    CHECK(s.spilledVolume() == 0.0);
    CHECK(s.fraction() == 1.0);
    CHECK(s.gridVolume() == doctest::Approx(s.initialVolume()).epsilon(1e-12));
    double maxDiff = 0;
    for (size_t i = 0; i < h0.size(); ++i) maxDiff = std::max(maxDiff, std::abs(s.depths()[i] - h0[i]));
    CHECK(maxDiff < 1e-9);  // 水平的汤面是平衡态
}

TEST_CASE("浅水汤：晃动但不洒时体积守恒到舍入误差（A1）") {
    const BowlShape b;
    SoupParams p;
    p.fill = 0.3;
    SoupSwe s;
    s.reset(b, p);
    double worst = 0;
    for (int i = 0; i < 120 * 10; ++i) {
        // 前后左右来回推，幅度不足以洒出
        const double t = i * kDt;
        s.step(glm::dvec3(1.5 * std::sin(7.0 * t), -9.81, 1.5 * std::cos(5.0 * t)), p, kDt);
        worst = std::max(worst, std::abs(s.gridVolume() - s.initialVolume()) / s.initialVolume());
    }
    CHECK(s.spilledVolume() == 0.0);
    CHECK(worst < 1e-9);  // 卡片要求 < 0.1%
    MESSAGE("晃动 10 s 体积相对误差最大 " << worst);
}

TEST_CASE("浅水汤：任意输入下 剩余 + 已洒 = 初始；体积只减不增；无 NaN、无负水深（A1）") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    uint32_t seed = 12345;
    auto rnd = [&] {
        seed = seed * 1664525u + 1013904223u;
        return (seed >> 8) / 16777216.0 * 2.0 - 1.0;
    };
    double prev = s.volume(), worst = 0;
    bool ok = true;
    glm::dvec3 g = kStill;
    for (int i = 0; i < 120 * 60; ++i) {
        if (i % 12 == 0) g = glm::dvec3(6.0 * rnd(), -9.81 + 8.0 * rnd(), 6.0 * rnd());  // 每 0.1 s 换一次
        s.step(g, p, kDt);
        const double v = s.volume();
        if (!(v <= prev) || v < 0 || !allFinite(s)) ok = false;
        prev = v;
        worst = std::max(worst, std::abs(s.gridVolume() + s.spilledVolume() - s.initialVolume()) / s.initialVolume());
    }
    CHECK(ok);
    CHECK(worst < 1e-9);
    CHECK(s.fraction() < 1.0);  // 这么折腾肯定洒了
    MESSAGE("随机输入 60 s：剩余 " << s.fraction() * 100 << "%，守恒误差 " << worst);
}

TEST_CASE("浅水汤：持续加速时汤面斜率稳定在 g_水平/|g_y|，方向正确") {
    const BowlShape b;
    SoupParams p;
    p.fill = 0.3;
    SoupSwe s;
    s.reset(b, p);
    // 向前加速 2 m/s²：g_eff = (0, −9.81, +2)，汤往后（+z）涌，后边高
    run(s, glm::dvec3(0.0, -9.81, 2.0), p, 8.0);
    const auto fit = s.fitPlane();
    CHECK(fit.slope.y == doctest::Approx(2.0 / 9.81).epsilon(0.02));
    CHECK(std::abs(fit.slope.x) < 1e-3);
    CHECK(fit.rippleRms < 1e-4);  // 平衡后是一块平面，没有波纹
    CHECK(s.fraction() == 1.0);
    // 左转（箱子不倾斜）：g_eff 向右，右边高
    SoupSwe t;
    t.reset(b, p);
    run(t, glm::dvec3(2.0, -9.81, 0.0), p, 8.0);
    CHECK(t.fitPlane().slope.x == doctest::Approx(2.0 / 9.81).epsilon(0.02));
}

TEST_CASE("浅水汤：晃动频率与解析解一致（Thacker：ω₀ = √(2ga)，与汤量无关）") {
    const BowlShape b;
    const double exactPeriod = 2.0 * kPi / std::sqrt(2.0 * 9.81 * b.a());
    for (const double fill : {0.3, 0.45}) {
        SoupParams p;
        p.fill = fill;
        p.damping = 1.0;  // 先用大阻尼让汤面稳稳地斜过去
        SoupSwe s;
        s.reset(b, p);
        run(s, glm::dvec3(0.5, -9.81, 0.0), p, 3.0);
        REQUIRE(s.fitPlane().slope.x == doctest::Approx(0.5 / 9.81).epsilon(0.05));
        p.damping = 0.0;  // 撤掉外力、关掉阻尼，让它自由晃
        std::vector<double> crossings;
        double prev = s.fitPlane().slope.x;
        for (int i = 1; i <= 120 * 4; ++i) {
            s.step(kStill, p, kDt);
            const double cur = s.fitPlane().slope.x;
            if ((prev > 0) != (cur > 0)) crossings.push_back((i - 1 + prev / (prev - cur)) * kDt);  // 线性插值过零点
            prev = cur;
        }
        REQUIRE(crossings.size() >= 6);
        const double period = 2.0 * (crossings.back() - crossings.front()) / static_cast<double>(crossings.size() - 1);
        MESSAGE("fill " << fill << "：实测周期 " << period << " s，解析 " << exactPeriod << " s（" << 1.0 / exactPeriod
                        << " Hz）");
        CHECK(period == doctest::Approx(exactPeriod).epsilon(0.05));
    }
}

TEST_CASE("浅水汤：外力撤掉后回摆，并逐渐静止；急推会起波纹，波纹会衰减（A2）") {
    const BowlShape b;
    SoupParams p;
    p.fill = 0.3;
    SoupSwe s;
    s.reset(b, p);
    run(s, glm::dvec3(0.0, -9.81, 2.0), p, 3.0);
    double minZ = 1e9, maxRipple = 0;
    for (int i = 0; i < 120; ++i) {
        s.step(kStill, p, kDt);
        const auto fit = s.fitPlane();
        minZ = std::min(minZ, fit.slope.y);
        maxRipple = std::max(maxRipple, fit.rippleRms);
    }
    CHECK(minZ < -0.05);  // 摆到另一侧
    MESSAGE("撤力后 1 s 内波纹最大 " << maxRipple * 1000 << " mm（均方根）");
    CHECK(maxRipple > 1e-4);  // 汤面不再是一块平面
    run(s, kStill, p, 10.0);
    const auto fit = s.fitPlane();
    CHECK(std::abs(fit.slope.y) < 0.005);
    CHECK(fit.rippleRms < 1e-4);
    CHECK(s.fraction() == 1.0);
}

TEST_CASE("浅水汤：急刹量级会洒；比碗沿还陡时几乎洒光；洒出记录在溢出事件里") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    double eventVol = 0;
    for (int i = 0; i < 120; ++i) {
        s.step(glm::dvec3(0.0, -9.81, 7.0), p, kDt);
        for (const auto& e : s.spillEvents()) {
            eventVol += e.volume;
            CHECK(e.speed > 0.0);
        }
    }
    CHECK(s.fraction() < 0.9);
    CHECK(eventVol == doctest::Approx(s.spilledVolume()).epsilon(1e-9));  // 事件里的体积加起来就是洒出量
    SoupSwe t;
    t.reset(b, p);
    run(t, glm::dvec3(0.0, -2.0, 9.0), p, 3.0);
    CHECK(t.fraction() < 0.05);
}

TEST_CASE("浅水汤：竖直颠簸（A4）：静止时不洒；有小的水平加速度时，颠簸让它洒得明显更多") {
    const BowlShape b;
    const SoupParams p;
    // 一次过坑：0.4 s，先顶起（最重 1.9 g），再下落（最轻 0.08 g）
    const double amp = 9.0, period = 0.4, pushAccel = 3.0;
    // 返回剩余比例。ax：水平加速度（1.5 s 内缓缓加上去，不引起晃动）；withBump：3 s 时过一个坑
    auto trial = [&](double ax, bool withBump) {
        SoupSwe s;
        s.reset(b, p);
        for (int i = 0; i < 120 * 6; ++i) {
            const double t = i * kDt;
            const double ay = withBump ? bumpAccel(t - 3.0, amp, period) : 0.0;
            s.step(glm::dvec3(ax * std::min(1.0, t / 1.5), -9.81 - ay, 0.0), p, kDt);  // g_eff = 重力 − 箱子的加速度
        }
        REQUIRE(allFinite(s));
        return s.fraction();
    };
    const double stillBump = trial(0.0, true);
    const double pushOnly = trial(pushAccel, false);
    const double pushBump = trial(pushAccel, true);
    MESSAGE("静止+颠簸 剩 " << stillBump * 100 << "%；只有 3 m/s² 剩 " << pushOnly * 100 << "%；两者叠加 剩 "
                            << pushBump * 100 << "%");
    CHECK(stillBump == 1.0);  // 纯竖直的颠簸不产生水平压差：静止的汤不洒
    CHECK(pushOnly == 1.0);   // 这点水平加速度单独不洒
    CHECK(pushBump < pushOnly - 0.02);  // 叠加后洒出明显更多
}

TEST_CASE("浅水汤：极端重力下仍稳定（子步自动加密，到上限后压低波速）") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    run(s, glm::dvec3(3.0, -9.81, 0.0), p, 0.5);
    run(s, glm::dvec3(3.0, -9.81 * 12.0, 0.0), p, 1.0);  // 12 g
    CHECK(s.lastSubsteps() == 8);
    CHECK(allFinite(s));
    run(s, kStill, p, 1.0);
    CHECK(s.lastSubsteps() <= 4);  // 正常重力下 3–4 小步
    CHECK(allFinite(s));
}

TEST_CASE("浅水汤：确定性：同样的输入，两次结果逐位相同（A6）") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s1, s2;
    s1.reset(b, p);
    s2.reset(b, p);
    for (int i = 0; i < 600; ++i) {
        const glm::dvec3 g(4.0 * std::sin(0.05 * i), -9.81, 5.0 * std::cos(0.03 * i));
        s1.step(g, p, kDt);
        s2.step(g, p, kDt);
    }
    CHECK(std::memcmp(s1.depths().data(), s2.depths().data(), s1.depths().size() * sizeof(double)) == 0);
    CHECK(s1.spilledVolume() == s2.spilledVolume());
}

TEST_CASE("浅水汤：查询接口：汤面高度、流速、加减水量") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    CHECK(s.surfaceAt({0.0, 0.0}) == doctest::Approx(p.fill * b.depth));
    CHECK(s.surfaceAt({1.0, 0.0}) == b.depth);  // 碗外：碗沿高度
    CHECK(s.rimGap() == doctest::Approx((1.0 - p.fill) * b.depth));
    CHECK(glm::length(s.velocityAt({0.0, 0.0})) == 0.0);
    const double v0 = s.volume();
    CHECK(s.addVolume({0.01, 0.0}, 1e-6) == doctest::Approx(1e-6));  // 加 1 mL
    CHECK(s.volume() == doctest::Approx(v0 + 1e-6));
    CHECK(s.gridVolume() == doctest::Approx(s.volume()).epsilon(1e-12));
    CHECK(s.addVolume({1.0, 0.0}, 1e-6) == 0.0);  // 碗外加不进去
    run(s, glm::dvec3(2.0, -9.81, 0.0), p, 0.1);
    CHECK(s.velocityAt({0.0, 0.0}).x > 0.0);  // g_eff 向右 → 汤往右流
}

TEST_CASE("浅水汤：性能（A5）：64×64 下一个 240 Hz 子步的耗时") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    const int steps = 2000;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i)
        s.step(glm::dvec3(2.0 * std::sin(0.02 * i), -9.81, 2.0 * std::cos(0.03 * i)), p, SoupSwe::kMaxSubDt);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / steps;
    MESSAGE("每个 240 Hz 子步 " << ms << " ms（内部 " << s.lastSubsteps() << " 小步）");
#ifdef NDEBUG
    CHECK(ms < 0.5);  // 只在 Release 下要求
#endif
}

TEST_CASE("汤面网格：静止时法线朝上、有汤处水深为正；没有汤的地方水深为负；索引合法") {
    const BowlShape b;
    const SoupParams p;
    SoupSwe s;
    s.reset(b, p);
    std::vector<box::SoupVertex> v;
    box::buildSoupSurface(s, nullptr, 1.0, -0.5f, 8e-4, v);
    const int n = s.n();
    REQUIRE(v.size() == static_cast<size_t>(n) * n);
    const box::SoupVertex& center = v[static_cast<size_t>(n / 2) * n + n / 2];
    CHECK(center.normal.y == doctest::Approx(1.0f));
    CHECK(center.depth == doctest::Approx(p.fill * b.depth).epsilon(0.02));
    CHECK(center.pos.y == doctest::Approx(-0.5 + p.fill * b.depth).epsilon(1e-4));  // yBase + 汤面高度
    CHECK(v[0].depth < 0.0f);  // 网格角上：碗外
    int wet = 0;
    for (const auto& vert : v) {
        CHECK(glm::length(vert.normal) == doctest::Approx(1.0f).epsilon(1e-4));
        if (vert.depth > 0.0f) ++wet;
    }
    CHECK(wet > n * n / 5);  // 汤面占碗口面积的 45%，碗口占网格的约 2/3
    CHECK(wet < n * n / 2);
    std::vector<uint32_t> idx;
    box::soupSurfaceIndices(n, idx);
    CHECK(idx.size() == static_cast<size_t>(n - 1) * (n - 1) * 6);
    for (const uint32_t i : idx) CHECK(i < v.size());
}
