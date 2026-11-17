#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <utility>

#include "ride/vehicle.h"

using ride::Vehicle;
using ride::VehicleControls;
using ride::VehicleParams;

namespace {
constexpr double kDt = 1.0 / 120.0;

// 按住 c 跑 seconds 秒
void run(Vehicle& v, const VehicleControls& c, const VehicleParams& p, double seconds) {
    const int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) v.step(c, p, kDt);
}
VehicleControls throttle() { VehicleControls c; c.throttle = true; return c; }
// 旧的倾角模型（倾角跟随，T003 / T003c）。T003b 之后默认是倾角动力学，旧模型的用例显式选它（D029）
VehicleParams followParams() { VehicleParams p; p.leanModel = 0.0; return p; }
constexpr double kDeg = 57.29577951308232;
}  // namespace

TEST_CASE("车辆：油门约 0.6 秒到满，0→40 km/h 约 4 秒（A1）") {
    VehicleParams p;
    Vehicle v;
    v.reset();
    double tFull = -1, t39 = -1;
    for (int i = 1; i <= 120 * 8; ++i) {
        v.step(throttle(), p, kDt);
        if (tFull < 0 && v.state().throttle >= 1.0) tFull = i * kDt;
        if (t39 < 0 && v.state().speed * 3.6 >= 39.0) t39 = i * kDt;
    }
    CHECK(tFull == doctest::Approx(0.6).epsilon(0.02));
    MESSAGE("到 39 km/h 用时 " << t39 << " s");
    CHECK(t39 > 3.6);
    CHECK(t39 < 4.4);
    // 一直按住也不会超过最高速
    CHECK(v.state().speed * 3.6 <= 40.0 + 1e-9);
    CHECK(v.state().speed * 3.6 > 39.9);
}

TEST_CASE("车辆：轻刹、急刹减速度不同，且不会倒车（A2）") {
    VehicleParams p;
    // 返回 {实测减速度, 预期减速度 = 刹车 + 滚阻 + 空气阻力(当时车速)}
    auto decelAfter = [&](bool hard) {
        Vehicle v;
        v.reset();
        run(v, throttle(), p, 6.0);  // 先到最高速
        VehicleControls c;
        (hard ? c.hardBrake : c.brake) = true;
        run(v, c, p, 0.5);           // 刹车力度建立完毕
        const double s = v.state().speed;
        return std::pair{-v.state().longAccel, (hard ? p.brakeHard : p.brakeLight) + p.roll + p.air * s * s};
    };
    const auto [light, lightExpect] = decelAfter(false);
    const auto [hard, hardExpect] = decelAfter(true);
    MESSAGE("轻刹 " << light << " m/s²，急刹 " << hard << " m/s²");
    CHECK(light == doctest::Approx(lightExpect).epsilon(0.01));
    CHECK(hard == doctest::Approx(hardExpect).epsilon(0.01));
    CHECK(hard > 2.0 * light);

    Vehicle v;
    v.reset();
    run(v, throttle(), p, 2.0);
    VehicleControls c;
    c.hardBrake = true;
    run(v, c, p, 5.0);
    CHECK(v.state().speed == 0.0);
}

TEST_CASE("车辆（倾角跟随）：转弯时车身倒向弯内，车速越高倾角越大（A3）") {
    VehicleParams p = followParams();
    auto leanAt = [&](double seconds, bool left) {
        Vehicle v;
        v.reset();
        run(v, throttle(), p, seconds);
        VehicleControls c = throttle();
        (left ? c.left : c.right) = true;
        run(v, c, p, 1.5);
        return v.state().lean;
    };
    CHECK(leanAt(1.0, true) > 0.0);   // 左转向左倒
    CHECK(leanAt(1.0, false) < 0.0);  // 右转向右倒
    CHECK(leanAt(3.0, true) > leanAt(1.0, true));
    // 倾角有上限：tan φ ≤ a_lat_max / g
    CHECK(leanAt(5.0, true) <= std::atan(p.maxLatAccel / 9.81) + 1e-6);
}

TEST_CASE("车辆：停着拧车把不会原地转圈") {
    VehicleParams p;
    Vehicle v;
    v.reset();
    VehicleControls c;
    c.left = true;
    run(v, c, p, 2.0);
    CHECK(v.state().heading == 0.0);
}

TEST_CASE("BoxInput：静止时等效重力竖直向下；直线加速时等效重力向后（A4）") {
    VehicleParams p;
    Vehicle v;
    v.reset();
    run(v, VehicleControls{}, p, 0.1);
    glm::vec3 g = v.boxInput().effectiveGravity();
    CHECK(g.x == doctest::Approx(0.0));
    CHECK(g.y == doctest::Approx(-9.81));
    CHECK(g.z == doctest::Approx(0.0));

    run(v, throttle(), p, 1.5);  // 油门已满、还没到最高速：加速度 ≈ 电机特性在当前车速的值
    const auto& b = v.boxInput();
    const double expect = Vehicle::motorAccel(v.state().speed, p);
    CHECK(b.linAccel.z == doctest::Approx(-expect).epsilon(0.02));  // 车头朝 -z，加速 = -z 方向
    g = b.effectiveGravity();
    CHECK(g.z == doctest::Approx(expect).epsilon(0.02));            // 箱里的东西「往后倒」
}

TEST_CASE("车辆：电机低速恒扭矩、高速恒功率，起步「窜」（Q3）") {
    VehicleParams p;
    // 电机特性：拐点前恒定，拐点处连续，之后 ∝ 1/v
    CHECK(Vehicle::motorAccel(0.0, p) == p.launchAccel);
    CHECK(Vehicle::motorAccel(p.baseSpeed() - 1e-9, p) == doctest::Approx(Vehicle::motorAccel(p.baseSpeed(), p)));
    CHECK(Vehicle::motorAccel(2 * p.baseSpeed(), p) == doctest::Approx(p.launchAccel / 2));

    Vehicle v;
    v.reset();
    run(v, throttle(), p, 0.2);  // 油门才拧到 1/3
    const double a02 = v.state().longAccel;
    MESSAGE("按下 0.2 s 时加速度 " << a02 << " m/s²");
    CHECK(a02 == doctest::Approx(std::pow(1.0 / 3.0, p.throttleGamma) * p.launchAccel).epsilon(0.03));

    double t15 = -1;
    for (int i = 1; i <= 120 * 3 && t15 < 0; ++i) {
        v.step(throttle(), p, kDt);
        if (v.state().speed * 3.6 >= 15.0) t15 = 0.2 + i * kDt;
    }
    MESSAGE("0→15 km/h 用时 " << t15 << " s");
    CHECK(t15 > 0);
    CHECK(t15 < 1.3);  // 原来的匀加速模型是 1.69 s
}

TEST_CASE("BoxInput（倾角跟随）：稳态转弯时等效重力几乎垂直于箱底（倾角 = 合力方向）") {
    VehicleParams p = followParams();
    Vehicle v;
    v.reset();
    run(v, throttle(), p, 6.0);
    VehicleControls c = throttle();
    c.left = true;
    run(v, c, p, 3.0);
    const auto& b = v.boxInput();
    const glm::vec3 g = b.effectiveGravity();
    MESSAGE("稳态左转：横向加速度 " << b.linAccel.x << "，等效重力 (" << g.x << ", " << g.y << ", " << g.z << ")");
    CHECK(b.linAccel.x < -2.0);              // 向心加速度指向左（-x）
    CHECK(std::abs(g.x) < 0.05 * std::abs(g.y));
    CHECK(b.angVel.y > 0.0);                 // 左转：绕 +y 转

    // lean_ratio 调小 → 车身倒得少，箱里出现横向「甩」
    VehicleParams q = p;
    q.leanRatio = 0.5;
    Vehicle w;
    w.reset();
    run(w, throttle(), q, 6.0);
    run(w, c, q, 3.0);
    CHECK(w.boxInput().effectiveGravity().x > 0.5);  // 等效重力指向弯外（+x）
}

TEST_CASE("车辆：同样的输入两次运行逐位相同") {
    VehicleParams p;
    Vehicle a, b;
    a.reset();
    b.reset();
    for (int i = 0; i < 2000; ++i) {
        VehicleControls c;
        c.throttle = (i / 300) % 2 == 0;
        c.left = (i / 170) % 3 == 1;
        c.brake = (i / 500) % 4 == 3;
        a.step(c, p, kDt);
        b.step(c, p, kDt);
    }
    CHECK(a.state().pos.x == b.state().pos.x);
    CHECK(a.state().pos.z == b.state().pos.z);
    CHECK(a.boxInput().linAccel.x == b.boxInput().linAccel.x);
}

TEST_CASE("车辆（倾角跟随）：倾角二阶平滑，入弯/出弯时箱子横向加速度不跳变（T003c）") {
    // 与 ride_turn 回放相同：加速 4 s → 左转 2 s → 松开 1 s → 右转 2 s → 松开
    VehicleParams p = followParams();
    Vehicle v;
    v.reset();
    VehicleControls c;
    c.throttle = true;
    run(v, c, p, 4.0);
    double maxStep = 0, prev = v.boxInput().linAccel.x;
    auto phase = [&](bool left, bool right, double seconds) {
        c.left = left;
        c.right = right;
        for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) {
            v.step(c, p, kDt);
            const double ax = v.boxInput().linAccel.x;
            maxStep = std::max(maxStep, std::abs(ax - prev));
            prev = ax;
        }
    };
    phase(true, false, 2.0);
    phase(false, false, 1.0);
    phase(false, true, 2.0);
    phase(false, false, 1.0);
    MESSAGE("横向加速度相邻两步最大变化 " << maxStep << " m/s²（一阶低通时约 12）");
    CHECK(maxStep < 3.0);

    // 复位后倾角速度也清零：静止时不会自己倒
    v.reset();
    CHECK(v.state().leanRate == 0.0);
    run(v, VehicleControls{}, p, 1.0);
    CHECK(v.state().lean == 0.0);
}
