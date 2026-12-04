#include <doctest/doctest.h>

#include <cmath>

#include "ride/rigid2d.h"

using namespace ride;

// T017 A2：带转动的二维冲量（公式见 docs/algorithms/collision.md「带转动的二维冲量」）
namespace {

Body2 makeBody(double mass, double len, double wid, glm::dvec2 pos, double yaw = 0.0) {
    Body2 b;
    b.pos = pos;
    b.yaw = yaw;
    b.invMass = 1.0 / mass;
    b.invInertia = 1.0 / boxInertia(mass, len, wid);
    b.halfLen = len * 0.5;
    b.halfWid = wid * 0.5;
    return b;
}

// 玩家：120 kg，不转（I = ∞）
Body2 player(glm::dvec2 vel) {
    Body2 b;
    b.vel = vel;
    b.invMass = 1.0 / 120.0;
    return b;
}

double angMomentum(const Body2& b, const glm::dvec2& p) {
    // 对点 p 的角动量：I·ω + m·(pos − p) × v（invInertia = 0 的刚体不转，只有第二项）
    const double m = 1.0 / b.invMass;
    const double I = b.invInertia > 0 ? 1.0 / b.invInertia : 0.0;
    return I * b.omega + m * cross2(b.pos - p, b.vel);
}

}  // namespace

TEST_CASE("刚体：正碰动量守恒，碰后法向相对速度 = −e × 碰前") {
    Body2 a = makeBody(3.0, 0.4, 0.4, {0.0, 0.0});
    Body2 b = makeBody(15.0, 1.7, 0.6, {1.0, 0.0});
    a.vel = {4.0, 0.0};
    const glm::dvec2 n(-1.0, 0.0);  // 从 b 指向 a
    const glm::dvec2 p(0.5, 0.0);   // 两个质心连线上：不转
    const double e = 0.3;
    const glm::dvec2 P0 = a.vel * 3.0 + b.vel * 15.0;
    const double vn0 = glm::dot(a.vel - b.vel, n);
    const ImpulseResult r = applyImpulse(a, b, p, n, e, 0.0);
    CHECK(r.jn > 0.0);
    const glm::dvec2 P1 = a.vel * 3.0 + b.vel * 15.0;
    CHECK(P1.x == doctest::Approx(P0.x).epsilon(1e-12));
    CHECK(P1.y == doctest::Approx(P0.y));
    CHECK(glm::dot(a.vel - b.vel, n) == doctest::Approx(-e * vn0));
    CHECK(a.omega == doctest::Approx(0.0));
    CHECK(b.omega == doctest::Approx(0.0));
    CHECK(a.awake);
    CHECK(b.awake);
    // 已经在分开：不给冲量
    const ImpulseResult r2 = applyImpulse(a, b, p, n, e, 0.0);
    CHECK(r2.jn == 0.0);
}

TEST_CASE("刚体：偏心碰撞会转，动量和对碰撞点的角动量守恒；手算 20 km/h 撞单车车头") {
    // 手算（卡片默认假设 5）：玩家 120 kg、5.56 m/s 横着撞上 15 kg 单车离中心 0.6 m 的地方，e = 0.2
    //   I = 15·(1.7² + 0.6²)/12 = 4.0625；(r × n)² / I = 0.36 / 4.0625 = 0.0886
    //   j = 1.2 · 5.556 / (1/120 + 1/15 + 0.0886) = 40.7 N·s
    //   单车 Δv = j/15 = 2.71 m/s，Δω = 0.6·j / I ≈ 6.0 rad/s
    const double v = 20.0 / 3.6;
    Body2 me = player({v, 0.0});
    me.pos = {-1.0, 0.6};
    Body2 bike = makeBody(15.0, 1.7, 0.6, {0.0, 0.0}, 0.0);  // 长边沿 z（yaw = 0 时 fwd = −z）
    const glm::dvec2 p(-0.3, 0.6);  // 单车左侧面上、离中心沿长边 0.6 m 的点
    const glm::dvec2 n(-1.0, 0.0);  // 从单车指向玩家
    const glm::dvec2 P0 = me.vel * 120.0;
    const double L0 = angMomentum(me, p) + angMomentum(bike, p);
    const ImpulseResult r = applyImpulse(me, bike, p, n, 0.2, 0.0);
    CHECK(r.jn == doctest::Approx(40.7).epsilon(0.01));
    CHECK(glm::length(bike.vel) == doctest::Approx(2.71).epsilon(0.01));
    CHECK(std::abs(bike.omega) == doctest::Approx(6.0).epsilon(0.02));
    const glm::dvec2 P1 = me.vel * 120.0 + bike.vel * 15.0;
    CHECK(P1.x == doctest::Approx(P0.x));
    CHECK(P1.y == doctest::Approx(P0.y));
    CHECK(angMomentum(me, p) + angMomentum(bike, p) == doctest::Approx(L0).epsilon(1e-9));
    // 碰撞点上的法向相对速度 = −e × 碰前
    CHECK(glm::dot(me.pointVel(p) - bike.pointVel(p), n) == doctest::Approx(-0.2 * -v));
}

TEST_CASE("刚体：默认假设 6 的手算表（正对中心撞，e = 0.2，玩家 120 kg）") {
    struct Row { double mass, kmh, dv, outV, decel, dist; bool crash; };
    // dv：玩家的 |Δv|；outV：杂物滑出速度；dist：滑出距离 = outV² / (2·decel)
    const Row rows[] = {
        {1.0, 30, 0.0826, 9.92, 5, 9.83, false},   // 塑料凳
        {2.0, 30, 0.164, 9.84, 5, 9.67, false},    // 纸箱
        {3.0, 30, 0.244, 9.76, 5, 9.52, false},    // 雪糕筒
        {3.0, 30, 0.244, 9.76, 8, 5.95, false},    // 垃圾袋
        {15.0, 20, 0.741, 5.93, 4, 4.39, false},   // 单车
        {15.0, 30, 1.111, 8.89, 4, 9.88, false},
        {20.0, 30, 1.429, 8.57, 3, 12.24, false},  // 垃圾桶
        {40.0, 20, 1.667, 5.00, 5, 2.50, false},   // 围挡
        {40.0, 30, 2.500, 7.50, 5, 5.63, true},
    };
    for (const Row& r : rows) {
        CAPTURE(r.mass);
        CAPTURE(r.kmh);
        Body2 me = player({0.0, -r.kmh / 3.6});
        me.pos = {0.0, 1.0};
        Body2 b = makeBody(r.mass, 0.5, 0.5, {0.0, 0.0});
        b.slideDecel = r.decel;
        const glm::dvec2 u = me.vel;
        applyImpulse(me, b, {0.0, 0.25}, {0.0, 1.0}, 0.2, 0.5);
        const double dv = glm::length(me.vel - u);
        CHECK(dv == doctest::Approx(r.dv).epsilon(0.01));
        CHECK((dv >= 2.0) == r.crash);  // ride.crash_speed 默认 2 m/s
        CHECK(glm::length(b.vel) == doctest::Approx(r.outV).epsilon(0.01));
        CHECK(b.omega == doctest::Approx(0.0));
        // 滑出去，靠摩擦停下
        const glm::dvec2 p0 = b.pos;
        for (int i = 0; i < 2000 && b.awake; ++i) integrate(b, 8.0, 1.0 / 120.0);
        CHECK_FALSE(b.awake);
        CHECK(glm::length(b.pos - p0) == doctest::Approx(r.dist).epsilon(0.01));
    }
}

TEST_CASE("刚体：摩擦匀减速，滑 v²/2a、转 ω²/2α 停下；睡着后一位不动") {
    Body2 b = makeBody(15.0, 1.7, 0.6, {3.0, -2.0}, 0.4);
    b.slideDecel = 4.0;
    b.vel = {3.0, 4.0};  // 5 m/s
    b.omega = -6.0;
    b.awake = true;
    const glm::dvec2 p0 = b.pos;
    const double y0 = b.yaw;
    int steps = 0;
    while (b.awake && steps < 10000) {
        integrate(b, 8.0, 1.0 / 120.0);
        ++steps;
    }
    CHECK(glm::length(b.pos - p0) == doctest::Approx(25.0 / 8.0).epsilon(1e-9));
    CHECK(b.yaw - y0 == doctest::Approx(-36.0 / 16.0).epsilon(1e-9));
    CHECK(steps >= 150);  // 1.25 s 停下平移（转动 0.75 s 就停了）；舍入可能多一步
    CHECK(steps <= 151);
    const Body2 rest = b;
    for (int i = 0; i < 100; ++i) integrate(b, 8.0, 1.0 / 120.0);
    CHECK(b.pos == rest.pos);
    CHECK(b.yaw == rest.yaw);
}

TEST_CASE("刚体：碰撞点取互相插进去的角；边对边擦过时取支撑点") {
    // a 的一个角插进 b
    Body2 a = makeBody(1.0, 1.0, 1.0, {0.0, 0.0}, 0.7853981633974483);  // 转 45°
    Body2 b = makeBody(1.0, 2.0, 2.0, {1.65, 0.0});
    Contact c;
    REQUIRE(obbVsObb(a.obb(), b.obb(), c));
    const glm::dvec2 cp = contactPoint(a.obb(), b.obb(), c);
    CHECK(cp.x == doctest::Approx(std::sqrt(0.5)).epsilon(1e-9));  // 右边那个角
    CHECK(cp.y == doctest::Approx(0.0).epsilon(1e-9));
    // 十字交叉：长条横竖叠在一起，四个角都不在对方里面 → 兜底给 a 朝 b 的角
    Obb2 x, y;
    x.center = {0.0, 0.0};
    x.halfU = 2.0;
    x.halfV = 0.2;
    y.center = {0.0, 0.1};
    y.u = {0.0, 1.0};
    y.v = {-1.0, 0.0};
    y.halfU = 2.0;
    y.halfV = 0.2;
    REQUIRE(obbVsObb(x, y, c));
    const glm::dvec2 sp = contactPoint(x, y, c);
    CHECK(std::isfinite(sp.x));
    CHECK(std::abs(sp.x) <= 2.0 + 1e-9);
}

TEST_CASE("刚体：推出按 1/m 分摊；推不动的一边不动") {
    Body2 me = player({0.0, 0.0});
    Body2 bike = makeBody(15.0, 1.7, 0.6, {0.0, 0.0});
    me.pos = {1.0, 0.0};
    separate(me, bike, {1.0, 0.0}, 0.1, 0.0);
    CHECK(me.pos.x - 1.0 == doctest::Approx(0.1 * (1.0 / 120.0) / (1.0 / 120.0 + 1.0 / 15.0)));
    CHECK(-bike.pos.x == doctest::Approx(0.1 * (1.0 / 15.0) / (1.0 / 120.0 + 1.0 / 15.0)));
    Body2 wall;
    wall.pos = {5.0, 0.0};
    separate(bike, wall, {-1.0, 0.0}, 0.2, 0.0);
    CHECK(wall.pos.x == 5.0);
}
