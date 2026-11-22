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
        // T011 碰撞（只在有障碍物的场景生效）和推车挪位
        {"ride.crash_speed", &P::crashSpeed, 0.2, 10.0, "碰撞：撞向墙的法向速度 ≥ 它算撞车（停车、锁定），否则算蹭墙 m/s（D048）"},
        {"ride.crash_time", &P::crashTime, 0.01, 0.5, "撞车时箱子感到的减速持续多久 s：越短冲击越猛（40 km/h、0.08 s：平均约 14 g，峰值约 22 g）"},
        {"ride.crash_lock", &P::crashLock, 0.0, 10.0, "撞车后多久不能起步 s"},
        {"ride.scrape_keep", &P::scrapeKeep, 0.0, 1.0, "蹭墙后车速保留的比例"},
        {"ride.scrape_time", &P::scrapeTime, 0.01, 0.5, "蹭墙时箱子冲击的持续时间 s"},
        {"ride.push_back_kmh", &P::pushBackKmh, 0.5, 8.0, "推车：后退的最快速度 km/h（停稳后再按 S 进入推车，W 上车）"},
        {"ride.push_accel", &P::pushAccel, 0.2, 10.0, "推车：速度变化的快慢 m/s²"},
        {"ride.push_turn_deg", &P::pushTurnDeg, 5.0, 180.0, "推车：A/D 原地转车头的最快角速度 °/s"},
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
    m_inContact = false;
    m_linSkip = 0;
    m_pulseDv = glm::dvec3(0.0);
    m_pulseT = m_pulseAge = 0;
    m_crashImpulse = 0;
}

Obb2 Vehicle::bodyObb(const State& s) {
    const glm::dvec2 fwd(-std::sin(s.heading), -std::cos(s.heading));   // 车头方向（世界 XZ）
    const glm::dvec2 right(std::cos(s.heading), -std::sin(s.heading));  // 车身 +x
    // 车身坐标的 z 朝后：车身 z = cz 的点在世界里位于 pos − fwd·cz
    const double cz = 0.5 * (kBodyBackZ + kBodyFrontZ);
    Obb2 b;
    b.center = glm::dvec2(s.pos.x, s.pos.z) - fwd * cz;
    b.u = fwd;
    b.v = right;
    b.halfU = 0.5 * (kBodyBackZ - kBodyFrontZ);
    b.halfV = kBodyHalfWidth;
    return b;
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

void Vehicle::step(const VehicleControls& in, const VehicleParams& p, double dt, const std::vector<Aabb2>* obstacles) {
    State& s = m_s;
    s.contactEvent = 0;

    // ---- 0. T011：撞车锁定和推车模式决定这一步哪些操作有效 ----
    // 不撞车、不推车时 c 和 in 完全相同，后面的计算和 T011 之前逐位一致
    VehicleControls c = in;
    const bool locked = s.crashTimer > 0;
    s.crashTimer -= dt;
    if (s.crashTimer < 1e-9) s.crashTimer = 0;  // 3.0 − 360·dt 在浮点下剩 1e-14 量级，不能因此多锁一步
    if (locked) c.throttle = c.left = c.right = false;  // 锁定：不能起步、不能压车（D048）
    // 进入推车：没锁定、车速低于双脚点地的车速、S「刚按下」。从行驶中一直按着 S 刹停不会进入（旧回放不受影响）
    if (!s.walking && !locked && in.brakePressed && s.speed < p.walkSpeedKmh / 3.6) s.walking = true;
    bool pushBack = false, pushLeft = false, pushRight = false;
    if (s.walking) {
        c.left = c.right = false;  // 推车时 A/D 是转车头，不是压车
        c.throttle = false;
        if (in.throttle) {
            // 按 W 上车：先让推车速度和转头都缓到 0（不让箱子挨一下），然后才交还油门
            if (s.pushSpeed == 0.0 && s.pushTurn == 0.0) {
                s.walking = false;
                c.throttle = true;
            }
        } else {
            pushBack = in.brake;
            pushLeft = in.left;
            pushRight = in.right;
        }
    }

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

    // ---- 4b. 推车（T011，D046）：骑行车速刹到 0 以后，S 慢慢往后推，A/D 原地转车头 ----
    // 两者都渐变（推车速度按 pushAccel，转头力度按 pushRise），箱子感到的加速度才是连续的
    if (s.walking) {
        const bool stopped = s.speed <= 0.0;
        const double target = (stopped && pushBack) ? -p.pushBackKmh / 3.6 : 0.0;
        s.pushSpeed = moveToward(s.pushSpeed, target, p.pushAccel * dt);
        const double turnTarget = stopped ? (pushLeft ? 1.0 : 0.0) - (pushRight ? 1.0 : 0.0) : 0.0;
        s.pushTurn = moveToward(s.pushTurn, turnTarget, dt / p.pushRise);
        s.heading += s.pushTurn * p.pushTurnDeg * kDegToRad * dt;
    }

    // ---- 5. 位置：沿车头方向前进（推车速度为 0 时和以前逐位相同）----
    const glm::dvec3 forward(-std::sin(s.heading), 0.0, -std::cos(s.heading));
    s.pos += forward * ((s.speed + s.pushSpeed) * dt);

    // ---- 6. 碰撞（T011）：必须在算箱子输入之前，推出墙外的位移才不会被差分成假加速度 ----
    if (obstacles) resolveCollisions(p, *obstacles);

    updateBoxInput(p, dt);
}

// ===== T011 碰撞：推出、判轻重、给箱子冲击 =====
// 流程（每个物理步一次，在位置更新之后、箱子输入之前）：
//   ① 用车的 OBB 和所有障碍物做分离轴测试，取穿透最深的那个，沿法线推出（多推 kSkin），最多 4 次；
//   ② 只在「刚碰上」的那一步判轻重：撞向墙的法向速度 v_n = −v·n
//        v_n ≥ crashSpeed → 撞车：车速清零、锁定 crashLock 秒，Δv = −v（整个速度）
//        否则           → 蹭墙：去掉法向分量、切向乘 scrapeKeep，Δv = v_后 − v_前
//      Δv 作为半正弦冲击脉冲传给箱子（updateBoxInput）；接下来两步不做位置差分；
//   ③ 一直贴着墙时：轨迹是光滑的，差分照常做。车头基本正对墙（夹角 < 45°）时车速清零，
//      不然一直按 W 车速会在原地涨上去，一转开就窜出去。
// 「刚碰上」用一个比推出量大的余量判断（kContactMargin），推出后仍算「贴着」，避免每隔一步就判一次新碰撞。
void Vehicle::resolveCollisions(const VehicleParams& p, const std::vector<Aabb2>& obstacles) {
    constexpr double kSkin = 1e-3;          // 推出时多推 1 mm，下一步不会因为舍入又算穿透
    constexpr double kContactMargin = 0.02; // 离墙 2 cm 以内都算「贴着」
    constexpr double kHeadOn = 0.7071;      // cos 45°
    State& s = m_s;

    auto deepest = [&](const Obb2& box, Contact& out) {
        bool any = false;
        for (const Aabb2& o : obstacles) {
            Contact c;
            if (obbVsAabb(box, o, c) && (!any || c.depth > out.depth)) {
                out = c;
                any = true;
            }
        }
        return any;
    };

    // ① 推出
    bool touched = false;
    glm::dvec2 normal(0.0);
    for (int iter = 0; iter < 4; ++iter) {
        Contact c;
        if (!deepest(bodyObb(s), c)) break;
        if (!touched) normal = c.normal;
        touched = true;
        s.pos.x += c.normal.x * (c.depth + kSkin);
        s.pos.z += c.normal.y * (c.depth + kSkin);
    }
    Contact rest;
    s.residualPen = deepest(bodyObb(s), rest) ? rest.depth : 0.0;

    // 推出之后是否仍「贴着」墙（下一步用来判断是不是刚碰上）
    Obb2 near = bodyObb(s);
    near.halfU += kContactMargin;
    near.halfV += kContactMargin;
    Contact dummy;
    const bool nearWall = deepest(near, dummy);

    if (touched) {
        // 判轻重用「墙面」的法线，不用分离轴给出的推出方向：车角顶到墙时，重叠最小的轴可能是车自己的侧面轴，
        // 它和车速垂直，算出来的法向速度是 0，蹭墙就漏判了。障碍物都是 AABB，墙面法线只有 ±x、±z 四种，
        // 取和推出方向最接近的那个
        normal = std::abs(normal.x) >= std::abs(normal.y) ? glm::dvec2(normal.x > 0 ? 1.0 : -1.0, 0.0)
                                                          : glm::dvec2(0.0, normal.y > 0 ? 1.0 : -1.0);
        const glm::dvec2 fwd(-std::sin(s.heading), -std::cos(s.heading));
        const double vScalar = s.speed + s.pushSpeed;  // 沿车头方向的速度（推车后退时为负）
        const glm::dvec2 vel = fwd * vScalar;
        const double vn = -glm::dot(vel, normal);
        if (!m_inContact && vn > 0.0) {
            // ② 刚碰上：判轻重
            glm::dvec2 dv;
            double pulseT;
            if (vn >= p.crashSpeed && !s.walking) {
                dv = -vel;
                s.speed = 0;
                s.throttle = 0;
                s.pushSpeed = 0;
                s.crashTimer = p.crashLock;
                ++s.crashCount;
                s.contactEvent = 2;
                pulseT = p.crashTime;
                m_crashImpulse = glm::length(dv);
            } else {
                const glm::dvec2 after = (vel - glm::dot(vel, normal) * normal) * p.scrapeKeep;
                dv = after - vel;
                s.speed *= p.scrapeKeep;
                s.pushSpeed *= p.scrapeKeep;
                ++s.scrapeCount;
                s.contactEvent = 1;
                pulseT = p.scrapeTime;
            }
            m_pulseDv = glm::dvec3(dv.x, 0.0, dv.y);
            m_pulseT = pulseT;
            m_pulseAge = 0;
            m_linSkip = 2;
        } else if (vScalar != 0.0 && -glm::dot(fwd * (vScalar > 0 ? 1.0 : -1.0), normal) > kHeadOn) {
            // ③ 一直顶着墙（夹角 < 45°）：车被墙挡住，速度清零
            s.speed = 0;
            s.pushSpeed = 0;
        }
    }
    // 迟滞：真碰上了才算「贴着」，之后只要还在 2 cm 以内就一直算贴着。
    // 不能只看 nearWall：那样车在碰上之前的一步就被算成贴着，真正碰上的那一步反而不判轻重
    m_inContact = touched || (m_inContact && nearWall);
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
    // T011：碰撞那一步轨迹有折角，接下来两步的差分会跨过它（出尖峰），这两步不做差分
    glm::dvec3 accelWorld(0.0);
    if (m_history >= 2 && m_linSkip == 0) accelWorld = (m_boxPos[0] - 2.0 * m_boxPos[1] + m_boxPos[2]) / (dt * dt);
    if (m_linSkip > 0) --m_linSkip;

    // T011 冲击脉冲：速度变化 Δv 在时间 T 内按半个正弦波施加，a(t) = (π·Δv / 2T)·sin(πt/T)。
    // 每步取这一步内的平均值 Δv·(cos(πt₀/T) − cos(πt₁/T)) / (2·dt)，所有步加起来正好是 Δv，不随步长变。
    // 半正弦从 0 开始、到 0 结束，箱子的加速度是连续的；T 越短，峰值 π·|Δv| / 2T 越大
    if (m_pulseAge < m_pulseT) {
        constexpr double kPi = 3.14159265358979323846;
        const double t0 = m_pulseAge, t1 = std::min(m_pulseAge + dt, m_pulseT);
        const double k = 0.5 * (std::cos(kPi * t0 / m_pulseT) - std::cos(kPi * t1 / m_pulseT));
        accelWorld += m_pulseDv * (k / dt);
        m_pulseAge += dt;
    }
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
    // 只在触发撑地或撞车的那一步非零（只进 CSV，箱子不读它；撞车的冲击走上面的加速度脉冲）
    m_box.impulse = static_cast<float>(std::max(m_footImpulse, m_crashImpulse));
    m_footImpulse = 0;
    m_crashImpulse = 0;

    m_prevAngVel = angVel;
    m_prevOrient = q;
    m_history = std::min(m_history + 1, 3);
}

}  // namespace ride
