#include "ride/vehicle.h"

#include <algorithm>
#include <cmath>

namespace ride {
namespace {

constexpr double kG = 9.81;

// 让 x 以每步最多 maxDelta 的幅度走向 target（用于油门、刹车、转向的「渐变」）
double moveToward(double x, double target, double maxDelta) {
    if (x < target) return std::min(target, x + maxDelta);
    return std::max(target, x - maxDelta);
}

}  // namespace

const std::vector<VehicleParamSpec>& vehicleParamSpecs() {
    using P = VehicleParams;
    static const std::vector<VehicleParamSpec> specs = {
        {"ride.launch_accel", &P::launchAccel, 0.5, 10.0, "起步（低速恒扭矩段）满油门净加速度 m/s²，越大越「窜」"},
        {"ride.base_speed_kmh", &P::baseSpeedKmh, 1.0, 40.0, "恒扭矩→恒功率的拐点车速 km/h；之后加速度 ∝ 1/v，越小后段越肉"},
        {"ride.throttle_gamma", &P::throttleGamma, 0.2, 2.0, "出力 = 油门力度^gamma；<1 拧一点就有大半劲，=1 线性"},
        {"ride.top_speed_kmh", &P::topSpeedKmh, 10.0, 80.0, "最高速度 km/h"},
        {"ride.top_taper", &P::topTaper, 0.1, 5.0, "离最高速还差多少 m/s 时开始收油（越大越早变平缓）"},
        {"ride.throttle_rise", &P::throttleRise, 0.05, 3.0, "按住 W 后油门从 0 到满的时间 s"},
        {"ride.throttle_fall", &P::throttleFall, 0.02, 2.0, "松开 W 后油门回落到 0 的时间 s"},
        {"ride.roll", &P::roll, 0.0, 2.0, "滚动阻力 m/s²：松油门后的基础减速"},
        {"ride.air", &P::air, 0.0, 0.05, "空气阻力系数：减速度 = air·v²"},
        {"ride.brake_light", &P::brakeLight, 0.5, 10.0, "轻刹（S）减速度 m/s²"},
        {"ride.brake_light_rise", &P::brakeLightRise, 0.01, 2.0, "轻刹力度建立时间 s（越长越柔和）"},
        {"ride.brake_hard", &P::brakeHard, 1.0, 15.0, "急刹（空格）减速度 m/s²"},
        {"ride.brake_hard_rise", &P::brakeHardRise, 0.01, 1.0, "急刹力度建立时间 s"},
        {"ride.brake_release", &P::brakeRelease, 0.01, 1.0, "松开刹车后力度回落时间 s"},
        {"ride.min_turn_radius", &P::minTurnRadius, 0.5, 20.0, "低速时最小转弯半径 m"},
        {"ride.max_lat_accel", &P::maxLatAccel, 0.5, 9.0, "高速转弯横向加速度上限 m/s²（越大越甩）"},
        {"ride.steer_rise", &P::steerRise, 0.02, 2.0, "按住 A/D 后转向打满的时间 s"},
        {"ride.steer_return", &P::steerReturn, 0.02, 2.0, "松开 A/D 后转向回正的时间 s"},
        {"ride.lean_tau", &P::leanTau, 0.01, 1.0, "倾角追随的等效时间常数 s（二阶临界阻尼）：越大车身反应越慢、入弯甩得越轻"},
        {"ride.lean_ratio", &P::leanRatio, 0.0, 1.5, "倾角比例：1 = 物理真实；调小 → 车身倒得少、箱子横向甩得多"},
        {"ride.box_height", &P::boxHeight, 0.3, 2.0, "保温箱中心离地高度 m"},
        {"ride.box_back", &P::boxBack, -0.5, 1.0, "保温箱中心在后轴后方的距离 m"},
    };
    return specs;
}

double Vehicle::maxCurvature(double speed, const VehicleParams& p) {
    // κ_max = 1 / (R_min + v²/a_lat)
    //   低速：v²/a_lat ≈ 0，半径 ≈ R_min（停着拧车把只是原地慢慢拐）
    //   高速：半径 ≈ v²/a_lat，于是横向加速度 v²·κ → a_lat，不会无限增大
    return 1.0 / (p.minTurnRadius + speed * speed / p.maxLatAccel);
}

double Vehicle::motorAccel(double speed, const VehicleParams& p) {
    // 轮毂电机的两段特性（净加速度 = 电机推力/质量 − 阻力，这里阻力另外抵消，所以只看净值）：
    //   恒扭矩段 v < v_b：控制器限流，扭矩封顶 → 加速度恒为 A₀，起步就是满劲
    //   恒功率段 v ≥ v_b：电池功率封顶 P = m·A₀·v_b，推力 = P/v → 加速度 = A₀·v_b/v
    // 两段在 v_b 处连续，没有突变
    const double vb = p.baseSpeed();
    return speed < vb ? p.launchAccel : p.launchAccel * vb / speed;
}

glm::dquat Vehicle::orientationOf(const State& s) {
    return glm::angleAxis(s.heading, glm::dvec3(0, 1, 0)) * glm::angleAxis(s.lean, glm::dvec3(0, 0, 1));
}

void Vehicle::reset(const glm::dvec3& pos, double heading) {
    m_s = State{};
    m_s.pos = pos;
    m_s.heading = heading;
    m_box = box::BoxInput{};
    m_history = 0;
    m_prevAngVel = glm::dvec3(0.0);
    m_prevOrient = orientation();
}

void Vehicle::step(const VehicleControls& c, const VehicleParams& p, double dt) {
    State& s = m_s;

    // ---- 1. 操作的「力度」：键盘只有按下/松开，这里把它变成随时间渐变的 0..1 ----
    const bool braking = c.brake || c.hardBrake;
    const double throttleTarget = (c.throttle && !braking) ? 1.0 : 0.0;  // 刹车时切断电机
    s.throttle = moveToward(s.throttle, throttleTarget,
                            dt / (throttleTarget > s.throttle ? p.throttleRise : p.throttleFall));
    s.brakeL = moveToward(s.brakeL, c.brake ? 1.0 : 0.0, dt / (c.brake ? p.brakeLightRise : p.brakeRelease));
    s.brakeH = moveToward(s.brakeH, c.hardBrake ? 1.0 : 0.0, dt / (c.hardBrake ? p.brakeHardRise : p.brakeRelease));

    // ---- 2. 纵向：电机 − 阻力 − 刹车 ----
    const double v = s.speed;
    const double resist = v > 0 ? p.roll + p.air * v * v : p.roll;
    // 电机出力 = 油门响应 × (电机特性 × 收油系数 + 抵消阻力)
    //   油门响应 u^γ：γ<1 时曲线前段陡，拧一点就有大半劲（电瓶车「一拧就窜」）
    //   接近最高速时线性收油，车速平滑贴上去
    const double taper = std::clamp((p.topSpeed() - v) / p.topTaper, 0.0, 1.0);
    const double response = std::pow(s.throttle, p.throttleGamma);
    const double motor = response * (motorAccel(v, p) * taper + resist);
    const double brake = std::min(p.brakeHard, s.brakeL * p.brakeLight + s.brakeH * p.brakeHard);
    double a = motor - resist - brake;
    double newSpeed = v + a * dt;
    if (newSpeed < 0) {  // 阻力和刹车只能让车停下，不能让它倒退
        newSpeed = 0;
        a = -v / dt;
    }
    s.speed = newSpeed;
    s.longAccel = a;

    // ---- 3. 转向：运动学自行车模型 ----
    const double steerTarget = (c.left ? 1.0 : 0.0) - (c.right ? 1.0 : 0.0);
    const bool returning = std::abs(steerTarget) < std::abs(s.steer) || steerTarget * s.steer < 0;
    s.steer = moveToward(s.steer, steerTarget, dt / (returning ? p.steerReturn : p.steerRise));
    const double kappa = s.steer * maxCurvature(s.speed, p);  // 曲率 1/m，正 = 左转
    const double yawRate = s.speed * kappa;                   // ω = v·κ：停着时不转
    s.heading += yawRate * dt;                                // 半隐式欧拉：用新速度、新曲率

    // ---- 4. 倾角：车身倒向「重力 + 离心力」的合力方向，再二阶平滑 ----
    //   目标：tan φ* = 横向加速度 / g = v²κ / g
    //   跟随：临界阻尼二阶系统 φ̈ = ω²(φ* − φ) − 2ω·φ̇，ω = 2/τ。
    //   为什么不用一阶低通（T003 原来的做法）：一阶低通只保证 φ、φ̇ 连续，目标一开始变化，
    //   φ̈ 就阶跃到 (dφ*/dt)/τ。箱子在高处，横向加速度 ≈ h·φ̈，于是入弯第一步就被甩 8 m/s²（L005 §2.5）。
    //   二阶跟随让 φ̈ 也从 0 连续建立。ω = 2/τ 使斜坡输入的稳态滞后（2r/ω）与原来的一阶（rτ）相同。
    //   离散化：本步内把 φ* 当常数，用临界阻尼的解析解推进 dt，任意 ω·dt 都稳定，不依赖帧率：
    //     e = φ − φ*，  e(t) = (e₀ + (φ̇₀ + ω e₀)t)·e^{−ωt}，  φ̇(t) = (φ̇₀ − ω(φ̇₀ + ω e₀)t)·e^{−ωt}
    const double leanTarget = p.leanRatio * std::atan(s.speed * s.speed * kappa / kG);
    {
        const double w = 2.0 / p.leanTau;
        const double e0 = s.lean - leanTarget, v0 = s.leanRate;
        const double k = v0 + w * e0;
        const double decay = std::exp(-w * dt);
        s.lean = leanTarget + (e0 + k * dt) * decay;
        s.leanRate = (v0 - w * k * dt) * decay;
    }

    // ---- 5. 位置：沿车头方向前进 ----
    const glm::dvec3 forward(-std::sin(s.heading), 0.0, -std::cos(s.heading));
    s.pos += forward * (s.speed * dt);

    updateBoxInput(p, dt);
}

// 箱子的运动 = 车身的刚体运动在「箱子中心」这一点的表现。
// 不推解析公式，直接对箱子中心的世界坐标做数值差分：倾斜摆动、转弯离心都自动包含在内。
void Vehicle::updateBoxInput(const VehicleParams& p, double dt) {
    const glm::dquat q = orientation();
    const glm::dvec3 boxPos = m_s.pos + q * glm::dvec3(0.0, p.boxHeight, p.boxBack);

    m_boxPos[2] = m_boxPos[1];
    m_boxPos[1] = m_boxPos[0];
    m_boxPos[0] = boxPos;

    // 角速度（车身坐标系）：相邻两步的姿态差 q_rel = q_prev⁻¹·q，小角度时 ω ≈ 2·(x,y,z)/dt
    glm::dvec3 angVel(0.0);
    if (m_history >= 1) {
        glm::dquat rel = glm::inverse(m_prevOrient) * q;
        if (rel.w < 0) rel = -rel;  // q 和 -q 是同一个旋转，取短的那条路
        angVel = glm::dvec3(rel.x, rel.y, rel.z) * (2.0 / dt);
    }
    glm::dvec3 angAccel(0.0);
    if (m_history >= 2) angAccel = (angVel - m_prevAngVel) / dt;

    // 线加速度（世界坐标）：二阶中心差分 a ≈ (p₀ − 2p₁ + p₂)/dt²，再转到箱子坐标系
    glm::dvec3 accelWorld(0.0);
    if (m_history >= 2) accelWorld = (m_boxPos[0] - 2.0 * m_boxPos[1] + m_boxPos[2]) / (dt * dt);
    const glm::dvec3 accelBox = glm::inverse(q) * accelWorld;

    // tilt：去掉航向，只留倾斜（箱子关心的是「相对竖直方向歪了多少」，不关心朝哪个方向骑）
    const glm::dquat yaw = glm::angleAxis(m_s.heading, glm::dvec3(0, 1, 0));
    const glm::dquat tilt = glm::inverse(yaw) * q;

    m_box.linAccel = glm::vec3(accelBox);
    m_box.angVel = glm::vec3(angVel);
    m_box.angAccel = glm::vec3(angAccel);
    m_box.tilt = glm::quat(tilt);
    m_box.impulse = 0.0f;

    m_prevAngVel = angVel;
    m_prevOrient = q;
    m_history = std::min(m_history + 1, 3);
}

}  // namespace ride
