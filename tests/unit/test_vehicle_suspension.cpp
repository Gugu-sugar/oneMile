#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "ride/road_surface.h"
#include "ride/vehicle.h"

using ride::RoadSurface;
using ride::Vehicle;
using ride::VehicleControls;
using ride::VehicleParams;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kG = 9.81;

// 一块覆盖 z ∈ [zFar, zNear] 的高台（宽 8 m）
RoadSurface plateau(double zFar, double zNear, double top) {
    RoadSurface s;
    s.addStep({{{-4.0, zFar}, {4.0, zNear}}, top});
    s.finalize();
    return s;
}

// 一列数的「向上穿过 level」的时刻（线性插值），用来量周期
std::vector<double> upCrossings(const std::vector<double>& y, double level, double t0, double dt) {
    std::vector<double> out;
    for (size_t i = 1; i < y.size(); ++i)
        if (y[i - 1] < level && y[i] >= level) out.push_back(t0 + dt * (i - 1 + (level - y[i - 1]) / (y[i] - y[i - 1])));
    return out;
}
}  // namespace

TEST_CASE("悬挂：平路上车身高度和箱子竖直加速度恒为 0（A4、A7）") {
    RoadSurface flat;
    flat.finalize();
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    c.throttle = true;
    double maxAy = 0;
    for (int i = 0; i < 1200; ++i) {
        v.step(c, p, kDt, nullptr, &flat);
        CHECK(v.state().pos.y == 0.0);
        CHECK(v.state().pitch == 0.0);
        maxAy = std::max(maxAy, std::abs(static_cast<double>(v.boxInput().linAccel.y)));
    }
    CHECK(maxAy < 1e-6);
}

TEST_CASE("悬挂：不传路面时没有起伏和俯仰（A6）") {
    const VehicleParams p;
    Vehicle v;
    VehicleControls c;
    c.throttle = true;
    for (int i = 0; i < 600; ++i) {
        v.step(c, p, kDt);
        CHECK(v.state().pos.y == 0.0);
        CHECK(v.state().pitch == 0.0);
        CHECK(v.state().shelfU == 0.0);
    }
}

TEST_CASE("悬挂：后端的固有频率和阻尼与设定一致（A7）") {
    // 1 m/s 慢慢骑上 5 mm 的高台，后轮上去以后后端自由振动；ζ 取小一点才能多数几个周期
    const RoadSurface road = plateau(-1000.0, -5.0, 0.005);
    VehicleParams p;
    p.suspZeta = 0.05;
    Vehicle v;
    v.overrideSpeed(1.0);
    const VehicleControls c;
    std::vector<double> yr;
    for (int i = 0; i < 120 * 12; ++i) {
        v.step(c, p, kDt, nullptr, &road);
        if (i * kDt > 6.0) yr.push_back(v.state().suspYR);  // 后轮在 t ≈ 5.1 s 上台
    }
    const auto ups = upCrossings(yr, 0.005, 6.0, kDt);
    REQUIRE(ups.size() >= 5);
    const double period = (ups.back() - ups.front()) / static_cast<double>(ups.size() - 1);
    const double expect = 1.0 / (p.suspHz * std::sqrt(1.0 - p.suspZeta * p.suspZeta));  // 有阻尼的周期
    MESSAGE("悬挂周期 " << period << " s，理论 " << expect << " s");
    CHECK(std::abs(period - expect) / expect < 0.02);

    // 相邻两个波峰之比 = exp(−2πζ/√(1−ζ²))
    std::vector<double> peaks;
    for (size_t i = 1; i + 1 < yr.size(); ++i)
        if (yr[i] > yr[i - 1] && yr[i] >= yr[i + 1] && yr[i] > 0.005) peaks.push_back(yr[i] - 0.005);
    REQUIRE(peaks.size() >= 3);
    const double ratio = peaks[2] / peaks[1];
    const double expectRatio = std::exp(-2.0 * 3.14159265358979 * p.suspZeta / std::sqrt(1.0 - p.suspZeta * p.suspZeta));
    MESSAGE("波峰衰减比 " << ratio << "，理论 " << expectRatio);
    CHECK(std::abs(ratio - expectRatio) / expectRatio < 0.05);
}

TEST_CASE("悬挂：下台阶时那一端自由落体、轮子离地，车头先往下点（A3、A7）") {
    // 5 m/s 从 15 cm 的高台上骑下来（高台在 z ∈ [−10, 1]，车开局就在上面）
    const RoadSurface road = plateau(-10.0, 1.0, 0.15);
    const VehicleParams p;
    Vehicle v;
    v.overrideSpeed(5.0);
    const VehicleControls c;
    bool sawAirF = false, sawFreeFall = false;
    double minPitch = 0;
    for (int i = 0; i < 120 * 5; ++i) {
        const double vf0 = v.state().suspVF;
        v.step(c, p, kDt, nullptr, &road);
        if (v.state().airF) {
            sawAirF = true;
            // 一整步都在空中时，速度正好减少 g·dt（4 个子步，每步 −g·h）
            if (std::abs((v.state().suspVF - vf0) / kDt + kG) < 1e-9) sawFreeFall = true;
        }
        minPitch = std::min(minPitch, v.state().pitch);
    }
    CHECK(sawAirF);
    CHECK(sawFreeFall);
    CHECK(minPitch < -0.02);  // 前轮先下去：车头朝下
    CHECK(v.state().pos.y == doctest::Approx(0.0).epsilon(1e-3));  // 最后落回路面
}

TEST_CASE("悬挂：过减速带前轮先颠、后轮后颠，箱子挨两下（A1、A7）") {
    RoadSurface road;
    ride::RoadBump b;
    b.a = {-4.0, -20.0};
    b.b = {4.0, -20.0};
    road.addBump(b);
    road.finalize();
    const VehicleParams p;
    Vehicle v;
    v.overrideSpeed(20.0 / 3.6);
    const VehicleControls c;
    double maxPitch = 0, minPitch = 0, minGy = 0, maxGy = -100;
    int firstFront = -1, firstRear = -1;
    for (int i = 0; i < 120 * 6; ++i) {
        v.step(c, p, kDt, nullptr, &road);
        const auto& s = v.state();
        if (firstFront < 0 && s.roadF > 1e-4) firstFront = i;
        if (firstRear < 0 && s.roadR > 1e-4) firstRear = i;
        maxPitch = std::max(maxPitch, s.pitch);
        minPitch = std::min(minPitch, s.pitch);
        const double gy = v.boxInput().effectiveGravity().y;
        minGy = std::min(minGy, gy);
        maxGy = std::max(maxGy, gy);
    }
    REQUIRE(firstFront >= 0);
    REQUIRE(firstRear > firstFront);
    // 两个轮子压上去相隔 轴距 / 车速 ≈ 0.216 s
    CHECK((firstRear - firstFront) * kDt == doctest::Approx(1.2 / (20.0 / 3.6)).epsilon(0.05));
    CHECK(maxPitch > 0.005);   // 前轮上去：车头抬起
    CHECK(minPitch < -0.005);  // 后轮上去：车头相对朝下
    MESSAGE("20 km/h 过减速带：等效重力竖直分量 " << minGy << " … " << maxGy << " m/s²（静止 −9.81）");
    CHECK(maxGy > -kG);  // 有一下「变轻」
}

TEST_CASE("货架弹簧：固有频率与设定一致，静止时不动（A4、A7）") {
    const double hz = 12.0, zeta = 0.05;
    double u = 0, vel = 0;
    // e ≡ 0：完全不动
    for (int i = 0; i < 1200; ++i) CHECK(Vehicle::integrateShelf(u, vel, 0.0, 0.0, hz, zeta, kDt) == 0.0);
    CHECK(u == 0.0);
    // e 从 0 跳到 1 m/s² 之后保持：围绕 u = e/ω² 自由振动
    const double w = 6.283185307179586 * hz;
    std::vector<double> us;
    double ePrev = 0;
    for (int i = 0; i < 120; ++i) {
        Vehicle::integrateShelf(u, vel, ePrev, 1.0, hz, zeta, kDt);
        ePrev = 1.0;
        us.push_back(u);
    }
    const auto ups = upCrossings(us, 1.0 / (w * w), 0.0, kDt);
    REQUIRE(ups.size() >= 6);
    const double period = (ups.back() - ups.front()) / static_cast<double>(ups.size() - 1);
    const double expect = 1.0 / (hz * std::sqrt(1.0 - zeta * zeta));
    MESSAGE("货架周期 " << period << " s，理论 " << expect << " s");
    CHECK(std::abs(period - expect) / expect < 0.02);
}
