// T003b 倾角动力学（VehicleParams::leanModel = 1，默认）的单元测试。
// 公式和符号见 docs/algorithms/vehicle-bicycle.md §2.6；旧模型的用例在 test_vehicle.cpp。
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

#include "ride/vehicle.h"

using ride::Vehicle;
using ride::VehicleControls;
using ride::VehicleParams;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kDeg = 57.29577951308232;

int steps(double seconds) { return static_cast<int>(std::lround(seconds / kDt)); }
void run(Vehicle& v, const VehicleControls& c, const VehicleParams& p, double seconds) {
    for (int i = 0; i < steps(seconds); ++i) v.step(c, p, kDt);
}
VehicleControls keys(bool w, bool a = false, bool d = false) {
    VehicleControls c;
    c.throttle = w;
    c.left = a;
    c.right = d;
    return c;
}
double leanDeg(const Vehicle& v) { return v.state().lean * kDeg; }

// 低速：把最高速限成 9 km/h（低于临界车速 12 km/h），骑到匀速
VehicleParams lowSpeedParams() {
    VehicleParams p;
    p.topSpeedKmh = 9.0;
    return p;
}
}  // namespace

TEST_CASE("倾角动力学：低速压车后松手，越倒越歪，直到单脚撑地（A1）") {
    const VehicleParams p = lowSpeedParams();
    Vehicle v;
    v.reset();
    run(v, keys(true), p, 3.0);
    CHECK(v.state().speed * 3.6 == doctest::Approx(9.0).epsilon(0.02));
    run(v, keys(true, true), p, 0.3);  // 点按 A 0.3 秒
    const double atRelease = leanDeg(v);
    CHECK(atRelease > 0.0);  // A = 向左压，左倒为正

    // 松手后不管它：压车力度回落完（0.25 s）之后，倾角仍然单调增大，直到撑地
    run(v, keys(true), p, p.pushFall);
    double prev = leanDeg(v), tFoot = -1;
    for (int i = 1; i <= steps(4.0) && tFoot < 0; ++i) {
        v.step(keys(true), p, kDt);
        if (v.state().footCount > 0) {
            tFoot = p.pushFall + i * kDt;
            break;
        }
        CHECK(leanDeg(v) > prev);
        prev = leanDeg(v);
    }
    MESSAGE("松手时 " << atRelease << "°，松手后 " << tFoot << " s 撑地");
    CHECK(tFoot > 0.5);
    CHECK(tFoot < 2.5);
}

TEST_CASE("倾角动力学：低速歪了以后按反方向能拽回来（A1）") {
    const VehicleParams p = lowSpeedParams();
    for (double delay : {0.2, 0.4, 0.6}) {
        Vehicle v;
        v.reset();
        run(v, keys(true), p, 3.0);
        run(v, keys(true, true), p, 0.3);
        run(v, keys(true), p, delay);  // 松手 delay 秒，这段时间车在自己往下倒
        const double before = leanDeg(v);
        // 按住 D 往回拽，直到「倾角 + 0.25 s × 倾角速度」小于 1°（留一点提前量）再松开
        double minAbs = 1e9;
        bool pulling = true;
        for (int i = 0; i < steps(1.5); ++i) {
            if (pulling && leanDeg(v) + 0.25 * v.state().leanRate * kDeg < 1.0) pulling = false;
            v.step(keys(true, false, pulling), p, kDt);
            minAbs = std::min(minAbs, std::abs(leanDeg(v)));
        }
        MESSAGE("松手 " << delay << " s 后开始拽：当时 " << before << "°，拽回到最小 " << minAbs << "°");
        CHECK(before > 5.0);
        CHECK(minAbs < 2.0);
        CHECK(v.state().footCount == 0);
    }
}

TEST_CASE("倾角动力学：高速按住能稳住，松手后几秒内自己回正（A2）") {
    VehicleParams p;
    Vehicle v;
    v.reset();
    run(v, keys(true), p, 6.0);
    double peak = 0;
    for (int i = 0; i < steps(2.5); ++i) {
        v.step(keys(true, true), p, kDt);
        peak = std::max(peak, leanDeg(v));
    }
    const double held = leanDeg(v);
    MESSAGE("40 km/h 按住 A 2.5 s：稳在 " << held << "°，过程中最大 " << peak << "°");
    CHECK(held > 12.0);
    CHECK(held < 18.0);
    CHECK(peak < 20.0);  // 没有冲过抓地极限（约 20.7°）
    CHECK(v.state().footCount == 0);

    double tBack = -1;
    for (int i = 1; i <= steps(8.0) && tBack < 0; ++i) {
        v.step(keys(true), p, kDt);
        if (std::abs(leanDeg(v)) < 2.0) tBack = i * kDt;
    }
    MESSAGE("松手后 " << tBack << " s 回到 2° 以内");
    CHECK(tBack > 1.0);  // 「慢慢」回正，不是弹回去
    CHECK(tBack < 6.0);
    run(v, keys(true), p, 4.0);
    CHECK(std::abs(leanDeg(v)) < 0.5);  // 之后不再晃回来
    CHECK(v.state().footCount == 0);
}

TEST_CASE("倾角动力学：倒过头单脚撑地：减速、冲击一次、扶正、恢复可控（A3）") {
    VehicleParams p = lowSpeedParams();
    p.footBoxScale = 1.0;  // 这个用例看物理真实的冲击；打折的效果在下一个用例里测
    Vehicle v;
    v.reset();
    run(v, keys(true), p, 3.0);
    const double limit = p.leanLimitDeg;

    // 按住 A 不放，直到撑地
    double maxLean = 0, speedAtFoot = 0;
    int impulseSteps = 0, guard = 0;
    while (v.state().footCount == 0 && guard++ < steps(5.0)) {
        v.step(keys(true, true), p, kDt);
        maxLean = std::max(maxLean, std::abs(leanDeg(v)));
        if (v.boxInput().impulse > 0.0f) ++impulseSteps;
    }
    REQUIRE(v.state().footCount == 1);
    CHECK(impulseSteps == 1);  // 触发的那一步
    CHECK(v.state().footTimer == doctest::Approx(p.footTime));
    speedAtFoot = v.state().speed;

    // 撑地期间：继续按着 W 和 A 也没用。车速只降不升，倾角被扶正，冲击不再重复
    double maxLat = 0, prevSpeed = speedAtFoot;
    for (int i = 0; i < steps(p.footTime) - 1; ++i) {
        v.step(keys(true, true), p, kDt);
        maxLean = std::max(maxLean, std::abs(leanDeg(v)));
        maxLat = std::max(maxLat, static_cast<double>(std::abs(v.boxInput().linAccel.x)));
        if (v.boxInput().impulse > 0.0f) ++impulseSteps;
        CHECK(v.state().speed <= prevSpeed);
        CHECK(v.state().throttle <= 1.0);
        prevSpeed = v.state().speed;
    }
    MESSAGE("撑地：最大倾角 " << maxLean << "°，车速 " << speedAtFoot * 3.6 << " → " << v.state().speed * 3.6
                              << " km/h，箱子横向加速度峰值 " << maxLat << " m/s²");
    CHECK(maxLean < limit + 3.0);
    CHECK(impulseSteps == 1);
    CHECK(v.state().speed < speedAtFoot - 1.0);
    CHECK(maxLat > 3.0);  // 箱子确实挨了一下

    // 时间到：恢复正常。此时车已扶正，按 W 能重新加速
    run(v, keys(false), p, 0.2);
    CHECK(v.state().footTimer == 0.0);
    CHECK(std::abs(leanDeg(v)) < 3.0);
    const double before = v.state().speed;
    run(v, keys(true), p, 1.0);
    CHECK(v.state().speed > before + 0.5);
    CHECK(v.state().footCount == 1);
}

TEST_CASE("倾角动力学：撑地时箱子感到的水平晃动按 foot_box_scale 打折，车本身的运动不变（D033）") {
    // 同一串输入跑两遍：不打折（1.0）和打三折（0.3）。记录撑地期间等效重力水平分量的平均值和峰值。
    // 峰值出现在刚撑住的头 0.08 s，那时折扣还在渐入，所以峰值降得不多；汤洒多少主要看整段的平均
    struct Result {
        double peakHoriz = 0, sumHoriz = 0, maxStep = 0, lean = 0, x = 0, z = 0, minGy = 0;
        int footSteps = 0;
        int foot = 0;
    };
    auto runOnce = [](double scale) {
        VehicleParams p = lowSpeedParams();
        p.footBoxScale = scale;
        Vehicle v;
        v.reset();
        run(v, keys(true), p, 3.0);
        Result r;
        glm::vec3 prev = v.boxInput().effectiveGravity();
        for (int i = 0; i < steps(5.0); ++i) {
            v.step(keys(true, v.state().footCount == 0), p, kDt);  // 按住 A 直到撑地，之后松开
            const glm::vec3 g = v.boxInput().effectiveGravity();
            if (v.state().footTimer > 0) {
                r.peakHoriz = std::max(r.peakHoriz, static_cast<double>(std::hypot(g.x, g.z)));
                r.sumHoriz += std::hypot(g.x, g.z);
                ++r.footSteps;
                r.maxStep = std::max(r.maxStep, static_cast<double>(std::abs(g.x - prev.x)));
            }
            r.minGy = std::min(r.minGy, static_cast<double>(g.y));
            prev = g;
        }
        r.lean = v.state().lean;
        r.x = v.state().pos.x;
        r.z = v.state().pos.z;
        r.foot = v.state().footCount;
        return r;
    };
    const Result full = runOnce(1.0), soft = runOnce(0.3);
    const double meanFull = full.sumHoriz / full.footSteps, meanSoft = soft.sumHoriz / soft.footSteps;
    MESSAGE("撑地期间水平等效重力：不打折 平均 " << meanFull << " 峰值 " << full.peakHoriz << "；打三折 平均 " << meanSoft << " 峰值 "
                                                << soft.peakHoriz << " m/s²");
    CHECK(full.foot >= 1);
    // 车的运动完全不受影响：只改了「箱子感觉到的」
    CHECK(soft.foot == full.foot);
    CHECK(soft.x == full.x);
    CHECK(soft.z == full.z);
    CHECK(soft.lean == full.lean);
    // 整段的平均值降到三成多（开头约 0.08 s 是渐入的，所以不是严格的 0.3 倍）；峰值不会变大
    CHECK(meanSoft < 0.45 * meanFull);
    CHECK(meanSoft > 0.25 * meanFull);
    CHECK(soft.peakHoriz <= full.peakHoriz);
    // 打折是渐入渐出的，没有另外造出一次跳变
    CHECK(soft.maxStep <= full.maxStep);
    // 竖直分量不动
    CHECK(soft.minGy == doctest::Approx(full.minGy));
}

TEST_CASE("倾角动力学：稳态转弯仍是协调转弯，等效重力几乎垂直于箱底（A4）") {
    VehicleParams p;
    Vehicle v;
    v.reset();
    run(v, keys(true), p, 6.0);
    run(v, keys(true, true), p, 3.0);
    const auto& b = v.boxInput();
    const glm::vec3 g = b.effectiveGravity();
    MESSAGE("40 km/h 按住 A 的稳态：倾角 " << leanDeg(v) << "°，横向加速度 " << b.linAccel.x << "，等效重力 (" << g.x
                                             << ", " << g.y << ", " << g.z << ")");
    CHECK(b.linAccel.x < -1.5);                    // 向心加速度指向左（-x）
    CHECK(b.angVel.y > 0.0);                       // 左转：绕 +y 转
    CHECK(std::abs(g.x) < 0.05 * std::abs(g.y));
    // 稳态时剩下的那点横向分量 ≈ (s_max − 1)·g·sinφ，方向指向弯外（+x）
    CHECK(g.x == doctest::Approx((p.selfSteerMax - 1.0) * 9.81 * std::sin(v.state().lean)).epsilon(0.15));
}

TEST_CASE("倾角动力学：先倒后拐，入弯/出弯时箱子横向等效重力比倾角跟随小得多") {
    // 与 ride_turn 回放相同：加速 4 s → 左 2 s → 松开 1 s → 右 2 s → 松开 1 s
    auto measure = [](const VehicleParams& p, double& lo, double& hi, double& maxStep, int& foot) {
        Vehicle v;
        v.reset();
        VehicleControls c = keys(true);
        run(v, c, p, 4.0);
        lo = hi = maxStep = 0;
        double prev = v.boxInput().effectiveGravity().x;
        auto phase = [&](bool a, bool d, double seconds) {
            c.left = a;
            c.right = d;
            for (int i = 0; i < steps(seconds); ++i) {
                v.step(c, p, kDt);
                const double gx = v.boxInput().effectiveGravity().x;
                lo = std::min(lo, gx);
                hi = std::max(hi, gx);
                maxStep = std::max(maxStep, std::abs(gx - prev));
                prev = gx;
            }
        };
        phase(true, false, 2.0);
        phase(false, false, 1.0);
        phase(false, true, 2.0);
        phase(false, false, 1.0);
        foot = v.state().footCount;
    };
    VehicleParams dyn, follow;
    follow.leanModel = 0.0;
    double lo1, hi1, st1, lo0, hi0, st0;
    int f1, f0;
    measure(dyn, lo1, hi1, st1, f1);
    measure(follow, lo0, hi0, st0, f0);
    MESSAGE("动力学 [" << lo1 << ", " << hi1 << "] 单步 " << st1 << "；跟随 [" << lo0 << ", " << hi0 << "] 单步 " << st0);
    CHECK(f1 == 0);
    CHECK(hi1 < 0.6 * hi0);
    CHECK(lo1 > 0.8 * lo0);
    CHECK(std::max(hi1, -lo1) < 3.0);
    CHECK(st1 < 0.5);  // 加速度连续建立，没有一步跳变
}

TEST_CASE("倾角动力学：不按 A/D 时和倾角跟随逐位相同；静止和停车不会自己倒") {
    VehicleParams dyn, follow;
    follow.leanModel = 0.0;
    Vehicle a, b;
    a.reset();
    b.reset();
    for (int i = 0; i < 3000; ++i) {
        VehicleControls c;
        c.throttle = (i / 300) % 2 == 0;
        c.brake = (i / 500) % 4 == 3;
        c.hardBrake = (i / 700) % 3 == 2;
        a.step(c, dyn, kDt);
        b.step(c, follow, kDt);
        REQUIRE(a.state().pos.z == b.state().pos.z);
        REQUIRE(a.state().pos.x == b.state().pos.x);
        REQUIRE(a.state().speed == b.state().speed);
        REQUIRE(a.state().lean == 0.0);
        REQUIRE(a.boxInput().linAccel.z == b.boxInput().linAccel.z);
        REQUIRE(a.boxInput().linAccel.x == b.boxInput().linAccel.x);
    }

    // 停着按 A：双脚点地，只歪一点点，不会倒，也不会原地转圈
    Vehicle v;
    v.reset();
    run(v, keys(false, true), dyn, 3.0);
    MESSAGE("静止按住 A 3 s：倾角 " << leanDeg(v) << "°");
    CHECK(std::abs(leanDeg(v)) < 6.0);
    CHECK(v.state().heading == 0.0);
    CHECK(v.state().footCount == 0);

    // 带着倾角轻刹到停：双脚接住，不触发撑地
    VehicleParams p25;
    p25.topSpeedKmh = 25.0;
    Vehicle w;
    w.reset();
    run(w, keys(true), p25, 4.0);
    run(w, keys(true, true), p25, 0.3);
    run(w, keys(true), p25, 0.4);
    VehicleControls brake;
    brake.brake = true;
    double maxLean = 0;
    for (int i = 0; i < steps(5.0); ++i) {
        w.step(brake, p25, kDt);
        maxLean = std::max(maxLean, std::abs(leanDeg(w)));
    }
    MESSAGE("带倾角轻刹到停：最大 " << maxLean << "°，最后 " << leanDeg(w) << "°");
    CHECK(w.state().speed == 0.0);
    CHECK(w.state().footCount == 0);
    CHECK(std::abs(leanDeg(w)) < 1.0);
}

TEST_CASE("倾角动力学：同样的输入两次运行逐位相同（含撑地）") {
    VehicleParams p;
    Vehicle a, b;
    a.reset();
    b.reset();
    for (int i = 0; i < 4000; ++i) {
        VehicleControls c;
        c.throttle = (i / 300) % 2 == 0;
        c.left = (i / 170) % 3 == 1;
        c.right = (i / 230) % 4 == 2;
        c.brake = (i / 500) % 4 == 3;
        a.step(c, p, kDt);
        b.step(c, p, kDt);
    }
    CHECK(a.state().footCount > 0);  // 这串乱按里确实撑过地，撑地的分支也被覆盖到
    CHECK(a.state().footCount == b.state().footCount);
    CHECK(a.state().pos.x == b.state().pos.x);
    CHECK(a.state().pos.z == b.state().pos.z);
    CHECK(a.state().lean == b.state().lean);
    CHECK(a.boxInput().linAccel.x == b.boxInput().linAccel.x);
}
