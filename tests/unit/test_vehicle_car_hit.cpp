#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "ride/collision.h"
#include "ride/vehicle.h"

using ride::Aabb2;
using ride::Contact;
using ride::MovingObb;
using ride::Obb2;
using ride::Vehicle;
using ride::VehicleControls;
using ride::VehicleParams;

namespace {
constexpr double kDt = 1.0 / 120.0;

Obb2 makeObb(glm::dvec2 c, double angle, double hu, double hv) {
    Obb2 b;
    b.center = c;
    b.u = {std::cos(angle), std::sin(angle)};
    b.v = {-std::sin(angle), std::cos(angle)};
    b.halfU = hu;
    b.halfV = hv;
    return b;
}

// 一辆沿 +x 开的汽车（长 4.5 m、宽 2 m），中心在 (x, z)
MovingObb carAt(double x, double z, double vx, int id = 7) {
    MovingObb m;
    m.box = makeObb({x, z}, 0.0, 2.25, 1.0);
    m.vel = {vx, 0.0};
    m.mass = 1200.0;
    m.id = id;
    return m;
}
}  // namespace

TEST_CASE("OBB 对 OBB：不转时和 OBB 对 AABB 结果相同；转 45° 的角缝里不算相交（A5）") {
    Contact a, b;
    const Obb2 car = makeObb({-0.3, 0.0}, 0.0, 0.5, 0.3);
    const Obb2 wallObb = makeObb({1.0, 0.0}, 0.0, 1.0, 5.0);  // x ∈ [0, 2]
    const Aabb2 wallAabb{{0.0, -5.0}, {2.0, 5.0}};
    REQUIRE(ride::obbVsObb(car, wallObb, a));
    REQUIRE(ride::obbVsAabb(car, wallAabb, b));
    CHECK(a.depth == doctest::Approx(b.depth));
    CHECK(a.normal.x == doctest::Approx(b.normal.x));
    CHECK(a.normal.y == doctest::Approx(b.normal.y));
    // 两个单位正方形，一个转 45°：中心相距 1.2，包围盒重叠，但转过的那个的角（伸出 √2/2 ≈ 0.707）还够不着
    // 另一个的边（0.5）：0.5 + 0.707 = 1.207 > 1.2，其实相交 0.007；挪到 1.21 就分开了
    CHECK(ride::obbVsObb(makeObb({0.0, 0.0}, 0.0, 0.5, 0.5), makeObb({1.2, 0.0}, 0.785398163, 0.5, 0.5), a));
    CHECK(a.depth == doctest::Approx(0.5 + std::sqrt(0.5) - 1.2).epsilon(1e-6));
    CHECK(a.normal.x == doctest::Approx(-1.0));  // 法线从 b 指向 a（a 在左边）
    CHECK_FALSE(ride::obbVsObb(makeObb({0.0, 0.0}, 0.0, 0.5, 0.5), makeObb({1.21, 0.0}, 0.785398163, 0.5, 0.5), a));
    // 斜着摆的两个长条：沿 x 分离轴看重叠，沿 b 的轴看分开
    CHECK_FALSE(ride::obbVsObb(makeObb({0.0, 0.0}, 0.785398163, 2.0, 0.2), makeObb({0.0, 1.0}, 0.785398163, 2.0, 0.2), a));
}

TEST_CASE("冲量法：手算的两个例子、动量守恒、恢复系数（A5，D059）") {
    const double m = 120.0, M = 1200.0, e = 0.2;
    SUBCASE("30 km/h 的车横着撞上停着的玩家：玩家被撞出 (1 + e)·M/(m + M)·v ≈ 9.09 m/s") {
        const double v = 30.0 / 3.6;
        const glm::dvec2 u(0.0), V(v, 0.0), n(1.0, 0.0);  // 车在左边往 +x 开，法线从车指向玩家
        const glm::dvec2 u2 = Vehicle::impulseResponse(u, m, V, M, n, e);
        CHECK(u2.x == doctest::Approx(1.2 * v * 1200.0 / 1320.0));
        CHECK(u2.x == doctest::Approx(9.0909).epsilon(1e-3));
        CHECK(u2.y == 0.0);
        // 动量守恒：汽车得到 −j/M
        const double j = m * (u2.x - u.x);
        const double V2 = V.x - j / M;
        CHECK(m * u.x + M * V.x == doctest::Approx(m * u2.x + M * V2));
        // 碰后分开的速度 = e × 碰前接近的速度
        CHECK((u2.x - V2) == doctest::Approx(e * v));
        // 滑行距离 v²/(2a)：6 m/s² 时约 6.89 m
        CHECK(u2.x * u2.x / (2.0 * 6.0) == doctest::Approx(6.887).epsilon(1e-3));
    }
    SUBCASE("玩家 20 km/h 正面撞上停着的车：被弹回约 0.5 m/s") {
        const double v = 20.0 / 3.6;
        const glm::dvec2 u2 = Vehicle::impulseResponse({v, 0.0}, m, {0.0, 0.0}, M, {-1.0, 0.0}, e);
        CHECK(u2.x == doctest::Approx(v - 1.2 * v * 1200.0 / 1320.0));
        CHECK(u2.x == doctest::Approx(-0.505).epsilon(1e-2));
    }
    SUBCASE("斜着撞：40 km/h 的玩家撞上横穿的车（车往 −x 开），切向摩擦 μ = 0.5 吃掉一部分沿车身的速度") {
        // 法向（从车指向玩家 = −x）：接近速度 8 m/s → Δu_n = 1.2 × 8 × 1200/1320 = 8.727 m/s
        // 切向：相对速度 11 m/s，摩擦最多吃掉 μ × 8.727 = 4.364 m/s（要全部吃掉得 10 m/s，不够）
        const glm::dvec2 u(0.0, -11.0), V(-8.0, 0.0), n(-1.0, 0.0);
        const glm::dvec2 free = Vehicle::impulseResponse(u, m, V, M, n, e);
        const glm::dvec2 fr = Vehicle::impulseResponse(u, m, V, M, n, e, 0.5);
        CHECK(free.x == doctest::Approx(-8.7273).epsilon(1e-3));
        CHECK(free.y == doctest::Approx(-11.0));
        CHECK(fr.x == doctest::Approx(-8.7273).epsilon(1e-3));
        CHECK(fr.y == doctest::Approx(-11.0 + 0.5 * 8.7273).epsilon(1e-3));
        // 摩擦够大时只吃到相对切向速度消失为止（不会反向）
        const glm::dvec2 big = Vehicle::impulseResponse(u, m, V, M, n, e, 5.0);
        CHECK(big.y == doctest::Approx(-11.0 + 11.0 * 1200.0 / 1320.0).epsilon(1e-6));
    }
    SUBCASE("已经在分开：不加冲量") {
        const glm::dvec2 u(3.0, 1.0);
        const glm::dvec2 u2 = Vehicle::impulseResponse(u, m, {1.0, 0.0}, M, {1.0, 0.0}, e);
        CHECK(u2.x == u.x);
        CHECK(u2.y == u.y);
    }
}

TEST_CASE("被车撞：横着撞上停着的玩家，滑出去约 6.9 m、锁 3 秒、箱子挨一下（A5）") {
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    const double carV = 30.0 / 3.6;
    // 玩家停在原点、车头朝 −z（车身宽 0.7 m）。汽车从左边开过来
    std::vector<MovingObb> movers = {carAt(-4.0, -0.55, carV)};
    int hitStep = -1;
    glm::dvec2 hitPos(0.0), slideAtHit(0.0);
    double peakAx = 0;
    for (int i = 0; i < 120 * 5; ++i) {
        // 车流先走（这里手动推），撞上以后车停住（场景里是停 3 秒）
        if (hitStep < 0) movers[0].box.center.x += carV * kDt;
        else movers[0].vel = {0.0, 0.0};
        v.step(c, p, kDt, nullptr, nullptr, &movers);
        peakAx = std::max(peakAx, std::abs(static_cast<double>(v.boxInput().linAccel.x)));
        if (v.state().carHitEvent > 0 && hitStep < 0) {
            hitStep = i;
            hitPos = {v.state().pos.x, v.state().pos.z};
            slideAtHit = v.state().slideVel;
            CHECK(v.state().carHitEvent == 2);
            CHECK(v.state().hitMover == 7);
            CHECK(v.state().crashTimer == doctest::Approx(p.crashLock));
        }
    }
    REQUIRE(hitStep >= 0);
    CHECK(slideAtHit.x == doctest::Approx(1.2 * carV * 1200.0 / 1320.0).epsilon(1e-6));
    CHECK(std::abs(slideAtHit.y) < 1e-9);
    const glm::dvec2 end(v.state().pos.x, v.state().pos.z);
    const double slid = end.x - hitPos.x;
    MESSAGE("被撞出 ", slideAtHit.x, " m/s，滑了 ", slid, " m；箱子横向加速度峰值 ", peakAx, " m/s²");
    CHECK(slid == doctest::Approx(slideAtHit.x * slideAtHit.x / (2.0 * p.slideDecel)).epsilon(0.02));
    CHECK(v.state().slideVel.x == 0.0);
    CHECK(v.state().carHitCount == 1);  // 只在刚碰上那一步交换一次动量
    CHECK(v.state().heading == 0.0);    // 车头方向不变
    // 箱子的横向冲击 ≈ 半正弦脉冲的峰值 π·Δv/(2·crashTime)
    CHECK(peakAx == doctest::Approx(3.14159265 * slideAtHit.x / (2.0 * p.crashTime)).epsilon(0.15));
}

TEST_CASE("被车撞出去又撞上楼：再判一次撞车，不穿墙，滑行停住（A5）") {
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    const double carV = 30.0 / 3.6;
    std::vector<MovingObb> movers = {carAt(-4.0, -0.55, carV)};
    const std::vector<Aabb2> walls = {{{3.0, -20.0}, {8.0, 20.0}}};  // 右边 3 m 处一堵墙（滑行要 6.9 m 才停）
    bool hit = false;
    int wallCrash = 0;
    double maxPen = 0;
    for (int i = 0; i < 120 * 4; ++i) {
        if (!hit) movers[0].box.center.x += carV * kDt;
        else movers[0].vel = {0.0, 0.0};
        v.step(c, p, kDt, &walls, nullptr, &movers);
        if (v.state().carHitEvent > 0) hit = true;
        if (hit && v.state().contactEvent == 2 && v.state().carHitEvent == 0) ++wallCrash;
        maxPen = std::max(maxPen, v.state().residualPen);
    }
    CHECK(hit);
    CHECK(wallCrash == 1);
    CHECK(maxPen <= 0.01);
    CHECK(v.state().slideVel.x == 0.0);
    CHECK(v.state().pos.x + 0.35 <= 3.0 + 1e-6);  // 车身右侧没进墙
}

TEST_CASE("低速顶着停着的车：只交换一次动量，不穿进去；没有车时和不传完全一样（A5、A7）") {
    const VehicleParams p;
    SUBCASE("骑进停着的车、锁定结束后一直顶着：只交换一次动量，不穿进去") {
        VehicleParams q = p;
        q.restitution = 0.0;  // 不弹回：碰完一直贴着车，锁定结束后油门把车顶在车上
        Vehicle v;
        VehicleControls c;
        c.throttle = true;
        // 车头前方 6 m 横着停一辆车（车长沿 x）
        std::vector<MovingObb> movers = {carAt(0.0, -6.0 - 1.45 - 1.0, 0.0)};
        double maxPen = 0;
        for (int i = 0; i < 120 * 6; ++i) {
            v.step(c, q, kDt, nullptr, nullptr, &movers);
            Contact ct;
            if (ride::obbVsObb(Vehicle::bodyObb(v.state()), movers[0].box, ct)) maxPen = std::max(maxPen, ct.depth);
        }
        CHECK(v.state().carHitCount == 1);
        CHECK(maxPen < 0.01);
    }
    SUBCASE("空的车列表 = 不传") {
        Vehicle a, b;
        VehicleControls c;
        const std::vector<MovingObb> none;
        for (int i = 0; i < 600; ++i) {
            c.throttle = i < 300;
            c.left = (i / 50) % 2 == 0;
            a.step(c, p, kDt);
            b.step(c, p, kDt, nullptr, nullptr, &none);
            REQUIRE(a.state().pos.x == b.state().pos.x);
            REQUIRE(a.state().pos.z == b.state().pos.z);
            REQUIRE(a.state().speed == b.state().speed);
            REQUIRE(a.state().lean == b.state().lean);
        }
    }
}
