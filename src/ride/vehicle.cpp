#include "ride/vehicle.h"

#include <algorithm>
#include <cmath>

namespace ride {
namespace {

constexpr double kG = 9.81;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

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
        {"ride.lean_model", &P::leanModel, 0.0, 1.0, "倾角模型：0 = 倾角跟随（旧，按住就拐、松手回正）；1 = 倾角动力学（压车、会倒、单脚撑地）"},
        {"ride.com_height", &P::comHeight, 0.3, 2.0, "动力学：等效摆长 m（重心高度）。越大倒得越慢、越好救"},
        {"ride.push_torque", &P::pushTorque, 0.5, 10.0, "动力学：压车力度 rad/s²。越大车身对 A/D 反应越快，也越容易压过头"},
        {"ride.push_lean_deg", &P::pushLeanDeg, 0.0, 40.0, "动力学：骑手想压到的倾角（度），压到这里就不再使劲；0 = 纯力矩（按住必倒）"},
        {"ride.push_rise", &P::pushRise, 0.02, 2.0, "动力学：按住 A/D 后压车力度到满的时间 s"},
        {"ride.push_fall", &P::pushFall, 0.02, 2.0, "动力学：松开 A/D 后压车力度回落的时间 s"},
        {"ride.lean_damping", &P::leanDamping, 0.0, 15.0, "动力学：倾角阻尼 1/s。越大车身越「肉」、越不晃"},
        {"ride.stable_speed_kmh", &P::stableSpeedKmh, 3.0, 40.0, "动力学：临界车速 km/h。低于它车越倒越歪，高于它松手会自己回正"},
        {"ride.self_steer_max", &P::selfSteerMax, 1.0, 3.0, "动力学：高速自稳强度（≥1）。越大松手回正越快，稳态转弯时汤往弯外偏得越多"},
        {"ride.lean_limit_deg", &P::leanLimitDeg, 15.0, 60.0, "动力学：倾角到多少度触发单脚撑地"},
        {"ride.walk_speed_kmh", &P::walkSpeedKmh, 0.5, 15.0, "动力学：这个车速以下双脚点地，车不会自己倒"},
        {"ride.walk_tau", &P::walkTau, 0.05, 2.0, "动力学：双脚点地时把车扶正的时间常数 s"},
        {"ride.foot_time", &P::footTime, 0.2, 5.0, "单脚撑地持续时间 s（期间油门和 A/D 无效）"},
        {"ride.foot_brake", &P::footBrake, 0.0, 10.0, "单脚撑地时的自动减速度 m/s²"},
        {"ride.foot_tau", &P::footTau, 0.1, 2.0, "单脚撑地时把车扶正的时间常数 s：越小撑得越猛，箱子挨的冲击越大"},
        {"ride.foot_box_scale", &P::footBoxScale, 0.0, 1.0, "单脚撑地期间箱子感到的水平晃动打几折：1 = 物理真实（汤基本全洒），越小洒得越少。人为减轻，不物理"},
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
    m_footImpulse = 0;
}

// ===== 模型 0：倾角跟随（T003 / T003c）=====
// A/D 直接决定曲率，倾角追着「协调转弯」的角度走。松手就回正，永远不会倒。
void Vehicle::stepSteerFollow(const VehicleControls& c, const VehicleParams& p, double dt) {
    State& s = m_s;
    s.footTimer = 0;  // 运行中从模型 1 切过来时，不留半截撑地状态

    // ---- 3. 转向：运动学自行车模型 ----
    const double steerTarget = (c.left ? 1.0 : 0.0) - (c.right ? 1.0 : 0.0);
    const bool returning = std::abs(steerTarget) < std::abs(s.steer) || steerTarget * s.steer < 0;
    s.steer = moveToward(s.steer, steerTarget, dt / (returning ? p.steerReturn : p.steerRise));
    const double kappa = s.steer * maxCurvature(s.speed, p);  // 曲率 1/m，正 = 左转
    s.curvature = kappa;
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
}

// ===== 模型 1：倾角动力学（T003b）=====
// 因果反过来：A/D 是「压车」，车身先倒；车顺着倒的方向拐。三条公式（推导见 docs/algorithms/vehicle-bicycle.md §2.6）：
//
//  ① 倒立摆：把车和人看成立在地上、长 h 的杆。重力让它继续倒，拐弯的离心力把它往回推：
//        φ̈ = [ g·sinφ − v²κ·cosφ ] / h + 骑手力矩 − c·φ̇
//     两项相等时 tanφ = v²κ/g，就是协调转弯。模型 0 直接让倾角等于它；这里它只是平衡点，车可以偏离。
//
//  ② 自稳转向：车往哪边倒，前轮就往哪边拐（前叉的拖曳距 + 骑手的本能），拐的量 ∝ tanφ：
//        κ = min(K, s_max·g/v²)·tanφ，  K = g / v_c²，  再限制在 ±κ_max(v)
//     代入 ①（小角度）：φ̈ ≈ (g/h)·(1 − s)·φ，  s = min((v/v_c)², s_max)
//        v < v_c → s < 1 → 倾角自己越来越大（离心力 ∝ v²，车慢时不够用）
//        v > v_c → s > 1 → 倾角自己慢慢回到 0
//     κ_max(v) 在这里是抓地极限：倾角超过 atan(v²κ_max/g) 后前轮再拐也托不住，车加速倒下去。
//
//  ③ 骑手力矩 = T·(u − |u|·φ/φ_p)：u 是压车力度（-1..1），φ_p 是骑手想压到的角度。
//     压到 φ_p 就不再使劲；反方向拽的时候括号里两项同号，力更大。φ_p = 0 时退化为纯力矩 T·u。
//
// 另外：车速低于 walkSpeed 时双脚点地（随车速渐入的回正弹簧），停车和起步不会倒；
//      |φ| ≥ 上限时单脚撑地：footTime 秒内 A/D 无效、自动刹车（在 step 第 1、2 段）、腿把车扶正。
void Vehicle::stepSteerDynamic(const VehicleControls& c, const VehicleParams& p, double dt) {
    State& s = m_s;
    const bool footDown = s.footTimer > 0;
    const double v = s.speed;

    // ---- 3a. 压车力度：和油门一样随时间渐变，保证骑手力矩连续（箱子的加速度才不会跳，L006）----
    const double pushTarget = footDown ? 0.0 : (c.left ? 1.0 : 0.0) - (c.right ? 1.0 : 0.0);
    const bool falling = std::abs(pushTarget) < std::abs(s.steer) || pushTarget * s.steer < 0;
    s.steer = moveToward(s.steer, pushTarget, dt / (falling ? p.pushFall : p.pushRise));

    // ---- 3b. 自稳转向：曲率由倾角决定（公式 ②）----
    //   增益 = min(K, s_max·g/v²)。写成比较 K·v² 和 s_max·g，避开 v = 0 时的除零
    const double vc = p.stableSpeedKmh / 3.6;
    const double K = kG / (vc * vc);
    const double gain = (K * v * v <= p.selfSteerMax * kG) ? K : p.selfSteerMax * kG / (v * v);
    const double kappaMax = maxCurvature(v, p);
    const double sinL = std::sin(s.lean), cosL = std::cos(s.lean);
    const double kappa = std::clamp(gain * sinL / cosL, -kappaMax, kappaMax);
    s.curvature = kappa;
    s.heading += v * kappa * dt;  // ω = v·κ：停着时不转

    // ---- 4. 倾角 ----
    if (footDown) {
        // 单脚撑地：腿撑着把车扶正。临界阻尼回到 0，用解析解推进（和模型 0 同一个公式，目标恒为 0）
        const double w = 2.0 / p.footTau;
        const double k = s.leanRate + w * s.lean;
        const double decay = std::exp(-w * dt);
        s.lean = (s.lean + k * dt) * decay;
        s.leanRate = (s.leanRate - w * k * dt) * decay;
        s.footTimer = std::max(0.0, s.footTimer - dt);
    } else {
        // 公式 ①③，再加双脚点地的回正弹簧（权重随车速从 1 线性降到 0）
        const double walk = std::clamp(1.0 - v / (p.walkSpeedKmh / 3.6), 0.0, 1.0);
        const double ww = 2.0 / p.walkTau;
        const double pushLean = p.pushLeanDeg * kDegToRad;
        const double push = p.pushTorque * (s.steer - (pushLean > 0 ? std::abs(s.steer) * s.lean / pushLean : 0.0));
        const double acc = (kG * sinL - v * v * kappa * cosL) / p.comHeight + push - p.leanDamping * s.leanRate -
                           walk * (ww * ww * s.lean + 2.0 * ww * s.leanRate);
        // 半隐式欧拉：先更新角速度，再用新角速度更新角度。最硬的一项是点地弹簧，
        // 默认 ω = 6 rad/s，ω·dt = 0.05，远在稳定范围（ω·dt < 2）以内
        s.leanRate += acc * dt;
        s.lean += s.leanRate * dt;

        // 倒过头：单脚撑地（不摔车）。冲击强度记成箱子被挡停的横向速度 h_box·|φ̇|（m/s）
        if (std::abs(s.lean) >= p.leanLimitDeg * kDegToRad) {
            s.footTimer = p.footTime;
            ++s.footCount;
            m_footImpulse = std::max(p.boxHeight * std::abs(s.leanRate), 1e-3);
        }
    }
}

void Vehicle::step(const VehicleControls& c, const VehicleParams& p, double dt) {
    State& s = m_s;

    // ---- 1. 操作的「力度」：键盘只有按下/松开，这里把它变成随时间渐变的 0..1 ----
    // 单脚撑地期间（只有倾角动力学模型会进入）：油门无效，自动刹车
    const bool footDown = s.footTimer > 0;
    const bool braking = c.brake || c.hardBrake || footDown;
    const double throttleTarget = (c.throttle && !braking) ? 1.0 : 0.0;  // 刹车时切断电机
    s.throttle = moveToward(s.throttle, throttleTarget,
                            dt / (throttleTarget > s.throttle ? p.throttleRise : p.throttleFall));
    s.brakeL = moveToward(s.brakeL, c.brake ? 1.0 : 0.0, dt / (c.brake ? p.brakeLightRise : p.brakeRelease));
    s.brakeH = moveToward(s.brakeH, c.hardBrake ? 1.0 : 0.0, dt / (c.hardBrake ? p.brakeHardRise : p.brakeRelease));
    // 撑地的自动刹车也渐入（和急刹同样的建立时间），不让纵向加速度一步跳变
    s.brakeF = moveToward(s.brakeF, footDown ? 1.0 : 0.0, dt / (footDown ? p.brakeHardRise : p.brakeRelease));

    // ---- 2. 纵向：电机 − 阻力 − 刹车 ----
    const double v = s.speed;
    const double resist = v > 0 ? p.roll + p.air * v * v : p.roll;
    // 电机出力 = 油门响应 × (电机特性 × 收油系数 + 抵消阻力)
    //   油门响应 u^γ：γ<1 时曲线前段陡，拧一点就有大半劲（电瓶车「一拧就窜」）
    //   接近最高速时线性收油，车速平滑贴上去
    const double taper = std::clamp((p.topSpeed() - v) / p.topTaper, 0.0, 1.0);
    const double response = std::pow(s.throttle, p.throttleGamma);
    const double motor = response * (motorAccel(v, p) * taper + resist);
    const double footBrake = s.brakeF * p.footBrake;
    const double brake =
        std::min(std::max(p.brakeHard, footBrake), s.brakeL * p.brakeLight + s.brakeH * p.brakeHard + footBrake);
    double a = motor - resist - brake;
    double newSpeed = v + a * dt;
    if (newSpeed < 0) {  // 阻力和刹车只能让车停下，不能让它倒退
        newSpeed = 0;
        a = -v / dt;
    }
    s.speed = newSpeed;
    s.longAccel = a;

    // ---- 3、4. 转向和倾角：两种模型二选一（D029）----
    if (p.dynamicLean()) stepSteerDynamic(c, p, dt);
    else stepSteerFollow(c, p, dt);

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
    glm::dvec3 accelBox = glm::inverse(q) * accelWorld;

    // tilt：去掉航向，只留倾斜（箱子关心的是「相对竖直方向歪了多少」，不关心朝哪个方向骑）
    const glm::dquat yaw = glm::angleAxis(m_s.heading, glm::dvec3(0, 1, 0));
    const glm::dquat tilt = glm::inverse(yaw) * q;

    // 单脚撑地时人为减轻箱子挨的那一下（D033，人试骑后选的方案 C）。
    // 物理上撑地一次汤基本全洒：箱子歪着约 30° 被扶了 0.7 s，碗装不住（T003b 检查记录）。
    // 做法：箱内模拟只看等效重力 g_eff = tilt⁻¹·g − a。撑地期间把 g_eff 的两个水平分量（箱子坐标系 x、z）
    // 乘上 w，竖直分量不动，再反算出一个「打过折的加速度」a' = tilt⁻¹·g − g_eff'。
    //   w = 1 − brakeF·(1 − footBoxScale)。brakeF 是撑地刹车的力度，进入撑地后约 0.08 s 从 0 涨到 1、
    //   结束后 0.1 s 落回 0，所以 w 是连续变化的，不会给箱子另加一次跳变。
    // 这一步不物理：姿态（tilt）和画面上的车都没变，只是箱子「感觉到的」变轻了。footBoxScale = 1 时完全不起作用。
    if (m_s.brakeF > 0 && p.footBoxScale < 1.0) {
        const double w = 1.0 - m_s.brakeF * (1.0 - p.footBoxScale);
        const glm::dvec3 gTilt = glm::inverse(tilt) * glm::dvec3(0.0, -kG, 0.0);
        const glm::dvec3 gEff = gTilt - accelBox;
        accelBox.x = gTilt.x - w * gEff.x;
        accelBox.z = gTilt.z - w * gEff.z;
    }

    m_box.linAccel = glm::vec3(accelBox);
    m_box.angVel = glm::vec3(angVel);
    m_box.angAccel = glm::vec3(angAccel);
    m_box.tilt = glm::quat(tilt);
    m_box.impulse = static_cast<float>(m_footImpulse);  // 只在触发撑地的那一步非零
    m_footImpulse = 0;

    m_prevAngVel = angVel;
    m_prevOrient = q;
    m_history = std::min(m_history + 1, 3);
}

}  // namespace ride
