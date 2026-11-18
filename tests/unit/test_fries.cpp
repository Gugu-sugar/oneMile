#include <doctest/doctest.h>

#include <chrono>
#include <cmath>

#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>

#include "box/fries.h"

using box::BoxInput;
using box::Fries;
using box::FriesBody;
using box::FriesLayout;
using box::FriesParams;

namespace {

constexpr double kDt = 1.0 / 120.0;

// 重力可以任意指定的输入：linAccel = −g_eff（tilt 为单位四元数时 g_eff = (0,−9.81,0) − linAccel）
BoxInput inputWithGeff(const glm::dvec3& g) {
    BoxInput in;
    in.linAccel = glm::vec3(glm::dvec3(0.0, -9.81, 0.0) - g);
    return in;
}

// 只有一根薯条的世界
FriesParams singleParams() {
    FriesParams p;
    p.count = 1;
    p.settleTime = 0.0;
    return p;
}

FriesBody& placeSingle(Fries& f, const glm::dvec3& pos, const glm::dvec3& axis) {
    FriesBody& b = f.bodiesForTest()[0];
    b = FriesBody{};
    b.pos = pos;
    b.rot = glm::rotation(glm::dvec3(0.0, 1.0, 0.0), glm::normalize(axis));
    return b;
}

// 箱子中央的开阔地（纸盒在右边，碰不到）
constexpr double kOpenX = -0.15, kOpenZ = 0.12;

void run(Fries& f, const BoxInput& in, const FriesParams& p, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) f.step(in, p, kDt);
}

}  // namespace

TEST_CASE("薯条：线段最近点") {
    double s = -1.0, t = -1.0;
    // 交叉
    box::closestSegmentSegment({-1, 0, 0}, {1, 0, 0}, {0, 1, -1}, {0, 1, 1}, s, t);
    CHECK(s == doctest::Approx(0.5));
    CHECK(t == doctest::Approx(0.5));
    // 端点最近
    box::closestSegmentSegment({0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {3, 1, 0}, s, t);
    CHECK(s == doctest::Approx(1.0));
    CHECK(t == doctest::Approx(0.0));
    // 平行：距离必须等于两条线的间距
    box::closestSegmentSegment({0, 0, 0}, {1, 0, 0}, {0.25, 1, 0}, {0.75, 1, 0}, s, t);
    const glm::dvec3 pa = glm::dvec3(0, 0, 0) + glm::dvec3(1, 0, 0) * s;
    const glm::dvec3 pb = glm::dvec3(0.25, 1, 0) + glm::dvec3(0.5, 0, 0) * t;
    CHECK(glm::length(pa - pb) == doctest::Approx(1.0));
}

TEST_CASE("薯条：点到盒子的有符号距离") {
    const box::FriesAabb a{{0, 0, 0}, {1, 1, 1}};
    glm::dvec3 q, n;
    CHECK(box::signedDistanceAabb(a, {0.5, 2.0, 0.5}, q, n) == doctest::Approx(1.0));
    CHECK(n.y == doctest::Approx(1.0));
    CHECK(box::signedDistanceAabb(a, {0.5, 0.9, 0.5}, q, n) == doctest::Approx(-0.1));
    CHECK(n.y == doctest::Approx(1.0));
    CHECK(q.y == doctest::Approx(1.0));
}

TEST_CASE("薯条：单根落地后平躺静止") {
    Fries f;
    const FriesParams p = singleParams();
    const FriesLayout l;
    f.reset(l, p);
    placeSingle(f, {kOpenX, l.floorY + 0.06, kOpenZ}, {0.3, 1.0, 0.2});
    run(f, BoxInput{}, p, 3.0);
    const FriesBody& b = f.bodies()[0];
    const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
    CHECK(std::abs(u.y) < 0.02);                                       // 躺平
    CHECK(b.pos.y == doctest::Approx(l.floorY + f.radius()).epsilon(0.1));  // 贴着地
    CHECK(glm::length(b.vel) < 0.01);
    CHECK(f.maxPenetration() < 0.001);
}

TEST_CASE("薯条：摩擦锥（斜面倾角小于 arctan μ 不滑，大于就滑）") {
    FriesParams p = singleParams();
    p.friction = 0.5;
    const FriesLayout l;
    const auto slideDistance = [&](double deg) {
        Fries f;
        f.reset(l, p);
        const double a = glm::radians(deg);
        const glm::dvec3 g(0.0, -9.81 * std::cos(a), 9.81 * std::sin(a));  // 朝 +z 下滑；薯条顺着 z 放，滑而不滚
        placeSingle(f, {kOpenX, l.floorY + f.radius(), -0.10}, {0.0, 0.0, 1.0});
        const double z0 = f.bodies()[0].pos.z;
        run(f, inputWithGeff(g), p, 0.5);
        return f.bodies()[0].pos.z - z0;
    };
    // arctan 0.5 = 26.57°
    CHECK(std::abs(slideDistance(20.0)) < 0.001);
    CHECK(slideDistance(33.0) > 0.05);
}

TEST_CASE("薯条：滚动阻力让滚动的薯条停下来") {
    const FriesLayout l;
    const auto travel = [&](double rolling) {
        FriesParams p = singleParams();
        p.rolling = rolling;
        Fries f;
        f.reset(l, p);
        FriesBody& b = placeSingle(f, {-0.15, l.floorY + f.radius(), -0.15}, {1.0, 0.0, 0.0});
        b.vel = {0.0, 0.0, 0.4};
        b.angVel = {0.4 / f.radius(), 0.0, 0.0};  // 纯滚动：v = ω·r
        run(f, BoxInput{}, p, 0.75);
        return f.bodies()[0].pos.z + 0.15;
    };
    CHECK(travel(0.0) == doctest::Approx(0.30).epsilon(0.02));  // 没有阻力：匀速滚 0.4 × 0.75 = 30 cm
    CHECK(travel(0.001) < 0.06);
}

TEST_CASE("薯条：恢复系数决定反弹高度") {
    FriesParams p = singleParams();
    p.restitution = 0.5;
    p.rolling = 0.0;
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    const double drop = 0.10;
    placeSingle(f, {kOpenX, l.floorY + f.radius() + drop, kOpenZ}, {1.0, 0.0, 0.0});
    double top = 0.0;
    bool landed = false;
    for (int i = 0; i < 120; ++i) {
        f.step(BoxInput{}, p, kDt);
        const double h = f.bodies()[0].pos.y - (l.floorY + f.radius());
        if (f.bodies()[0].vel.y > 0.0) landed = true;
        if (landed) top = std::max(top, h);
    }
    CHECK(landed);
    CHECK(top == doctest::Approx(0.25 * drop).epsilon(0.15));  // 反弹高度 = e²·下落高度
}

TEST_CASE("薯条：箱子猛顶时贴着盒底不会假反弹") {
    FriesParams p = singleParams();
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    placeSingle(f, {kOpenX, l.floorY + f.radius(), kOpenZ}, {1.0, 0.0, 0.0});
    run(f, BoxInput{}, p, 0.5);
    // 等效重力 −150 m/s²：每个 240 Hz 子步速度变化 0.625 m/s，远超反弹阈值 0.2 m/s
    double top = 0.0;
    for (int i = 0; i < 60; ++i) {
        f.step(inputWithGeff({0.0, -150.0, 0.0}), p, kDt);
        top = std::max(top, f.bodies()[0].pos.y - (l.floorY + f.radius()));
    }
    CHECK(top < 0.0005);
}

TEST_CASE("薯条：落定后 20 根都在盒内，静止 10 秒不抖不穿透（A1）") {
    const FriesParams p;
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    REQUIRE(f.bodies().size() == 20);
    CHECK(f.inTrayCount() == 20);
    const std::vector<FriesBody> start = f.bodies();
    double maxPen = 0.0;
    for (int i = 0; i < 1200; ++i) {
        f.step(BoxInput{}, p, kDt);
        maxPen = std::max(maxPen, f.maxPenetration());
    }
    double maxDrift = 0.0;
    for (size_t i = 0; i < start.size(); ++i) maxDrift = std::max(maxDrift, glm::length(f.bodies()[i].pos - start[i].pos));
    MESSAGE("最大穿透 mm = ", maxPen * 1e3, "，最大漂移 mm = ", maxDrift * 1e3, "，醒着 ", f.awakeCount());
    CHECK(maxPen < 0.001);
    CHECK(maxDrift < 0.001);
    CHECK(f.inTrayCount() == 20);
    CHECK(f.awakeCount() == 0);
}

TEST_CASE("薯条：不休眠时堆也稳定（A1）") {
    FriesParams p;
    p.sleepTime = 1e9;
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    const std::vector<FriesBody> start = f.bodies();
    double maxPen = 0.0;
    for (int i = 0; i < 1200; ++i) {
        f.step(BoxInput{}, p, kDt);
        maxPen = std::max(maxPen, f.maxPenetration());
    }
    double maxDrift = 0.0, maxSpeed = 0.0;
    for (size_t i = 0; i < start.size(); ++i) {
        maxDrift = std::max(maxDrift, glm::length(f.bodies()[i].pos - start[i].pos));
        maxSpeed = std::max(maxSpeed, glm::length(f.bodies()[i].vel));
    }
    MESSAGE("不休眠：最大穿透 mm = ", maxPen * 1e3, "，最大漂移 mm = ", maxDrift * 1e3, "，最大速度 mm/s = ", maxSpeed * 1e3);
    CHECK(maxPen < 0.001);
    CHECK(maxDrift < 0.001);
    CHECK(maxSpeed < 0.01);
    CHECK(f.awakeCount() == 20);
}

TEST_CASE("薯条：无外力时总动能不增加（A2）") {
    FriesParams p;
    p.settleTime = 0.0;
    p.count = 20;
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    // 给每根一个确定的初速度，在箱子里乱撞
    int k = 0;
    for (FriesBody& b : f.bodiesForTest()) {
        ++k;
        b.vel = glm::dvec3(std::sin(k * 1.7), std::cos(k * 2.3), std::sin(k * 3.1)) * 0.8;
        b.angVel = glm::dvec3(std::cos(k * 0.9), std::sin(k * 1.3), std::cos(k * 2.7)) * 5.0;
    }
    const BoxInput zeroG = inputWithGeff({0.0, 0.0, 0.0});
    double prev = f.kineticEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int i = 0; i < 600; ++i) {
        f.step(zeroG, p, kDt);
        const double e = f.kineticEnergy();
        worstRise = std::max(worstRise, e - prev);
        prev = e;
    }
    MESSAGE("初始动能 mJ = ", e0 * 1e3, "，最终 mJ = ", prev * 1e3, "，单步最大增量 J = ", worstRise);
    CHECK(worstRise <= 1e-9);
    CHECK(prev < e0);
}

TEST_CASE("薯条：猛颠同时有水平加速度，能颠出纸盒（A3）") {
    const FriesParams p;
    const FriesLayout l;
    // 和 box_test 的 Tab 同样的脉冲：a_y = 40·sin(2πt/0.15)，lateral 是同时存在的水平加速度（z 向，相当于刹车）
    const auto jolt = [&](Fries& f, float lateral, double& top) {
        const double T = 0.15, A = 40.0;
        for (int n = 0; n < 5; ++n) {
            for (int i = 0; i < 108; ++i) {
                BoxInput in;
                in.linAccel.z = lateral;
                if (i < 18) in.linAccel.y = static_cast<float>(A * std::sin(2.0 * 3.14159265358979 * i * kDt / T));
                f.step(in, p, kDt);
                for (const FriesBody& b : f.bodies()) top = std::max(top, b.pos.y - l.floorY);
            }
        }
        run(f, BoxInput{}, p, 2.0);
    };
    Fries still, braking;
    still.reset(l, p);
    braking.reset(l, p);
    double topStill = 0.0, top = 0.0;
    jolt(still, 0.0f, topStill);
    jolt(braking, 3.0f, top);
    MESSAGE("只有竖直猛颠：盒内 ", still.inTrayCount(), " / 20，最高离箱底 mm = ", topStill * 1e3);
    MESSAGE("猛颠 + 3 m/s² 刹车：盒内 ", braking.inTrayCount(), " / 20，最高离箱底 mm = ", top * 1e3);
    CHECK(topStill > 0.06);          // 确实飞过了 5 cm 的盒壁
    CHECK(braking.inTrayCount() < 20);
    for (const FriesBody& b : braking.bodies()) {  // 没有穿出箱子
        CHECK(std::abs(b.pos.x) < l.boxHalfWidth);
        CHECK(std::abs(b.pos.z) < l.boxHalfWidth);
        CHECK(b.pos.y > l.floorY);
    }
}

TEST_CASE("薯条：休眠后等效重力变化会叫醒") {
    const FriesParams p;
    const FriesLayout l;
    Fries f;
    f.reset(l, p);
    run(f, BoxInput{}, p, 2.0);
    CHECK(f.awakeCount() == 0);
    f.step(inputWithGeff({3.0, -9.81, 0.0}), p, kDt);
    CHECK(f.awakeCount() == 20);
}

TEST_CASE("薯条：同样的输入结果逐位相同") {
    const FriesParams p;
    const FriesLayout l;
    Fries a, b;
    a.reset(l, p);
    b.reset(l, p);
    for (int i = 0; i < 240; ++i) {
        BoxInput in;
        in.linAccel = glm::vec3(3.0f * std::sin(i * 0.05f), 20.0f * std::sin(i * 0.3f), 2.0f);
        a.step(in, p, kDt);
        b.step(in, p, kDt);
    }
    for (size_t i = 0; i < a.bodies().size(); ++i) {
        CHECK(a.bodies()[i].pos.x == b.bodies()[i].pos.x);
        CHECK(a.bodies()[i].pos.y == b.bodies()[i].pos.y);
        CHECK(a.bodies()[i].pos.z == b.bodies()[i].pos.z);
    }
}

TEST_CASE("薯条：单步耗时（A5，Release 才检查阈值）") {
    const FriesParams p;
    const FriesLayout l;
    Fries f;
    const auto r0 = std::chrono::steady_clock::now();
    f.reset(l, p);  // 含 2 秒的预先落定，按 R 复位时会卡这么久
    MESSAGE("复位耗时 ", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count(), " ms");
    const int steps = 1200;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i) {
        BoxInput in;
        in.linAccel = glm::vec3(3.0f * std::sin(i * 0.03f), 8.0f * std::sin(i * 0.2f), 2.0f * std::cos(i * 0.04f));
        f.step(in, p, kDt);
    }
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    const double perSubstep = us / (2.0 * steps);
    MESSAGE("每个 240 Hz 子步平均 ", perSubstep, " µs");
#ifdef NDEBUG
    CHECK(perSubstep < 1000.0);
#endif
}
