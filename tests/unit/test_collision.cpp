#include <doctest/doctest.h>

#include <cmath>

#include "ride/city_gen.h"
#include "ride/collision.h"

using namespace ride;

namespace {
Obb2 rotatedBox(glm::dvec2 c, double angle, double hu, double hv) {
    Obb2 b;
    b.center = c;
    b.u = {std::cos(angle), std::sin(angle)};
    b.v = {-std::sin(angle), std::cos(angle)};
    b.halfU = hu;
    b.halfV = hv;
    return b;
}
}  // namespace

TEST_CASE("OBB 对 AABB：分离、相交、贴边（A5）") {
    const Aabb2 wall{{0.0, -5.0}, {2.0, 5.0}};  // x ∈ [0, 2]
    Contact c;
    // 车在墙左边 1 m 外：分离
    CHECK_FALSE(obbVsAabb(rotatedBox({-1.5, 0.0}, 0.0, 0.5, 0.3), wall, c));
    // 只碰到边（右沿正好在 x = 0）：不算相交
    CHECK_FALSE(obbVsAabb(rotatedBox({-0.5, 0.0}, 0.0, 0.5, 0.3), wall, c));
    // 插进去 0.2 m：法线朝 -x（从墙指向车），深度 0.2
    REQUIRE(obbVsAabb(rotatedBox({-0.3, 0.0}, 0.0, 0.5, 0.3), wall, c));
    CHECK(c.depth == doctest::Approx(0.2));
    CHECK(c.normal.x == doctest::Approx(-1.0));
    CHECK(c.normal.y == doctest::Approx(0.0));
    // 从右边插进去：法线朝 +x
    REQUIRE(obbVsAabb(rotatedBox({2.4, 0.0}, 0.0, 0.5, 0.3), wall, c));
    CHECK(c.normal.x == doctest::Approx(1.0));
    CHECK(c.depth == doctest::Approx(0.1));
}

TEST_CASE("OBB 对 AABB：旋转 45° 的车用角去顶墙（A5）") {
    const Aabb2 wall{{0.0, -5.0}, {2.0, 5.0}};
    const double h = 0.5;  // 正方形半边长，45° 时角离中心 h·√2 ≈ 0.707
    Contact c;
    CHECK_FALSE(obbVsAabb(rotatedBox({-0.75, 0.0}, 0.7853981633974483, h, h), wall, c));  // 角还差 4 cm
    REQUIRE(obbVsAabb(rotatedBox({-0.6, 0.0}, 0.7853981633974483, h, h), wall, c));
    CHECK(c.depth == doctest::Approx(h * std::sqrt(2.0) - 0.6).epsilon(1e-9));
    CHECK(c.normal.x == doctest::Approx(-1.0));
    // 推出后就不再相交
    Obb2 out = rotatedBox({-0.6, 0.0}, 0.7853981633974483, h, h);
    out.center += c.normal * (c.depth + 1e-6);
    CHECK_FALSE(obbVsAabb(out, wall, c));
}

TEST_CASE("城市碰撞体：每栋楼一个，加 4 堵边界墙把地图围死") {
    const CityLayout L = generateCity(CityParams{}, 1);
    const auto cols = cityColliders(L);
    CHECK(cols.size() == L.volumes.size() + 4);
    Contact c;
    // 车骑到地图外沿：四个方向都会碰到墙
    const glm::dvec2 mid = (L.mapMin + L.mapMax) * 0.5;
    const glm::dvec2 probes[4] = {{L.mapMin.x, mid.y}, {L.mapMax.x, mid.y}, {mid.x, L.mapMin.y}, {mid.x, L.mapMax.y}};
    for (const auto& p : probes) {
        bool hit = false;
        for (const auto& w : cols) hit |= obbVsAabb(rotatedBox(p, 0.3, 0.9, 0.35), w, c);
        CHECK(hit);
    }
    // 出生点（原点）不在任何碰撞体里
    for (const auto& w : cols) CHECK_FALSE(obbVsAabb(rotatedBox({0.0, -0.55}, 1.5707963, 0.9, 0.35), w, c));
}

TEST_CASE("线段对三维盒子（相机避墙用）") {
    double t = 0;
    REQUIRE(segmentVsBox({0, 1, 0}, {0, 1, 10}, {-1, 0, 4}, {1, 5, 6}, t));
    CHECK(t == doctest::Approx(0.4));
    CHECK_FALSE(segmentVsBox({0, 1, 0}, {0, 1, 10}, {2, 0, 4}, {3, 5, 6}, t));  // 旁边
    CHECK_FALSE(segmentVsBox({0, 8, 0}, {0, 8, 10}, {-1, 0, 4}, {1, 5, 6}, t));  // 从楼顶上方越过
    CHECK_FALSE(segmentVsBox({0, 1, 0}, {0, 1, 3}, {-1, 0, 4}, {1, 5, 6}, t));   // 线段没够着
}
