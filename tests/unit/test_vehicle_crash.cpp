#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "ride/collision.h"
#include "ride/vehicle.h"

using ride::Aabb2;
using ride::Vehicle;
using ride::VehicleControls;
using ride::VehicleParams;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST_CASE("撞车：40 km/h 正面撞墙，不穿墙、车速归零、锁 3 秒、冲击是平滑的脉冲（A1、A2、A5）") {
    const VehicleParams p;
    const std::vector<Aabb2> walls = {{{-50.0, -125.0}, {50.0, -120.0}}};  // 车前方 120 m 一堵墙
    Vehicle v;
    VehicleControls c;
    c.throttle = true;
    int crashStep = -1;
    double speedAtCrash = 0, maxPen = 0, peakAz = 0;
    for (int i = 0; i < 120 * 20 && crashStep < 0; ++i) {
        const double before = v.state().speed;
        v.step(c, p, kDt, &walls);
        maxPen = std::max(maxPen, v.state().residualPen);
        if (v.state().contactEvent == 2) {
            crashStep = i;
            speedAtCrash = before;
        }
    }
    REQUIRE(crashStep >= 0);
    CHECK(speedAtCrash > 39.0 / 3.6);
    CHECK(v.state().speed == 0.0);
    CHECK(v.state().crashCount == 1);
    CHECK(v.state().pos.z > -120.0 + 1.45 - 1e-6);  // 车头没进墙（车头在后轮前 1.45 m）

    // 锁定期间一直按着 W：车不动；箱子的减速脉冲峰值 ≈ π·v / (2·crashTime)，没有更大的尖峰
    const double expectPeak = kPi * speedAtCrash / (2.0 * p.crashTime);
    double lockedFor = 0;
    for (int i = 0; i < 360; ++i) {
        peakAz = std::max(peakAz, std::abs(static_cast<double>(v.boxInput().linAccel.z)));
        v.step(c, p, kDt, &walls);
        maxPen = std::max(maxPen, v.state().residualPen);
        if (v.state().crashTimer > 0) {
            lockedFor += kDt;
            CHECK(v.state().speed == 0.0);
            CHECK(v.state().throttle == 0.0);
        }
    }
    MESSAGE("撞墙车速 ", speedAtCrash * 3.6, " km/h；箱子减速峰值 ", peakAz, " m/s²（预期 ", expectPeak, "）");
    CHECK(maxPen <= 0.01);
    CHECK(lockedFor == doctest::Approx(p.crashLock - kDt).epsilon(0.02));
    CHECK(peakAz == doctest::Approx(expectPeak).epsilon(0.1));
    // 锁定结束：再走一步，油门又能起作用（车头顶着墙，所以车速仍被墙挡成 0）
    v.step(c, p, kDt, &walls);
    CHECK(v.state().crashTimer == 0.0);
    CHECK(v.state().throttle > 0.0);
}

TEST_CASE("蹭墙：10° 擦着墙走，不锁定、继续往前、车速打折（D048）") {
    const VehicleParams p;
    const std::vector<Aabb2> walls = {{{-20.0, -500.0}, {-5.0, 500.0}}};  // 左边一堵长墙，墙面 x = -5
    Vehicle v;
    v.reset(glm::dvec3(-2.0, 0.0, 0.0), 10.0 * kPi / 180.0);  // 车头偏左 10°，迟早擦到墙
    VehicleControls c;
    c.throttle = true;
    bool scraped = false;
    double speedBefore = 0;
    for (int i = 0; i < 120 * 6; ++i) {
        const double sb = v.state().speed;
        v.step(c, p, kDt, &walls);
        if (v.state().contactEvent == 1 && !scraped) {
            scraped = true;
            speedBefore = sb;
            CHECK(v.state().speed == doctest::Approx(sb * p.scrapeKeep).epsilon(0.01));  // 同一步里先加速、后打折
        }
        CHECK(v.state().residualPen <= 0.01);
    }
    REQUIRE(scraped);
    MESSAGE("蹭墙时车速 ", speedBefore * 3.6, " km/h");
    CHECK(v.state().crashCount == 0);
    CHECK(v.state().crashTimer == 0.0);
    const double z0 = v.state().pos.z;
    for (int i = 0; i < 120; ++i) v.step(c, p, kDt, &walls);
    CHECK(v.state().pos.z < z0 - 1.0);  // 还在沿墙往前走
}

TEST_CASE("推车挪位：停稳后再按 S 进入，S 后退、A 转车头、W 上车（D046）") {
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    c.brake = true;
    c.brakePressed = true;
    v.step(c, p, kDt);
    CHECK(v.state().walking);
    c.brakePressed = false;
    for (int i = 0; i < 240; ++i) v.step(c, p, kDt);  // 按住 S 2 秒
    CHECK(v.state().pushSpeed == doctest::Approx(-p.pushBackKmh / 3.6));
    CHECK(v.state().pos.z > 1.0);  // 往后（+z）退了 1 m 以上
    CHECK(v.state().speed == 0.0);

    c.brake = false;
    c.left = true;
    const double h0 = v.state().heading;
    for (int i = 0; i < 120; ++i) v.step(c, p, kDt);
    CHECK(v.state().heading > h0 + 0.5);  // 原地转了 30° 以上
    CHECK(std::abs(v.state().lean) < 0.05);  // 推车时不压车

    c.left = false;
    c.throttle = true;
    v.step(c, p, kDt);
    CHECK(v.state().walking);  // 推车速度和转头还没缓到 0，先不上车
    for (int i = 0; i < 120; ++i) v.step(c, p, kDt);
    CHECK_FALSE(v.state().walking);
    CHECK(v.state().speed > 0.5);  // 上车骑走
}

TEST_CASE("推车挪位：从行驶中一直按着 S 刹停，不会进入推车") {
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    c.throttle = true;
    for (int i = 0; i < 240; ++i) v.step(c, p, kDt);
    c = VehicleControls{};
    c.brake = true;
    c.brakePressed = true;  // 高速时按下 S
    v.step(c, p, kDt);
    c.brakePressed = false;
    for (int i = 0; i < 120 * 6; ++i) v.step(c, p, kDt);
    CHECK(v.state().speed == 0.0);
    CHECK_FALSE(v.state().walking);
    CHECK(v.state().pushSpeed == 0.0);
}

TEST_CASE("撞车锁定期间按 S 不会进入推车") {
    const VehicleParams p;
    const std::vector<Aabb2> walls = {{{-50.0, -40.0}, {50.0, -35.0}}};
    Vehicle v;
    VehicleControls c;
    c.throttle = true;
    for (int i = 0; i < 120 * 10 && v.state().crashCount == 0; ++i) v.step(c, p, kDt, &walls);
    REQUIRE(v.state().crashCount == 1);
    VehicleControls s;
    s.brake = s.brakePressed = true;
    v.step(s, p, kDt, &walls);
    CHECK_FALSE(v.state().walking);
}

TEST_CASE("不传障碍物和传一个碰不到的障碍物，结果逐位相同") {
    const VehicleParams p;
    const std::vector<Aabb2> far = {{{1000.0, 1000.0}, {1001.0, 1001.0}}};
    Vehicle a, b;
    for (int i = 0; i < 120 * 10; ++i) {
        VehicleControls c;
        c.throttle = i < 600;
        c.left = (i / 90) % 3 == 1;
        c.right = (i / 90) % 3 == 2;
        c.brake = i > 900;
        a.step(c, p, kDt);
        b.step(c, p, kDt, &far);
        REQUIRE(a.state().pos == b.state().pos);
        REQUIRE(a.state().speed == b.state().speed);
        REQUIRE(a.boxInput().linAccel == b.boxInput().linAccel);
    }
}
