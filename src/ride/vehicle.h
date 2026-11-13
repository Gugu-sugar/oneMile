#pragma once
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "box/box_input.h"

namespace ride {

// 电瓶车的全部可调参数。默认值就是 tuning.json 的默认值（场景用 vehicleParamSpecs() 登记）。
// 单位：米、秒、弧度；速度 m/s，加速度 m/s²。
struct VehicleParams {
    // 电机：低速恒扭矩（加速度 = launchAccel），过了拐点 baseSpeedKmh 后恒功率（加速度 ∝ 1/v）。
    // 所以起步「窜」、后段「肉」，这是轮毂电机的典型特性（见 docs/algorithms/vehicle-bicycle.md §2.1）
    double launchAccel = 5.0;       // 满油门、低速段的净加速度
    double baseSpeedKmh = 13.0;     // 恒扭矩 → 恒功率的拐点车速 km/h
    double throttleGamma = 0.5;     // 出力 = 油门力度^gamma：<1 时拧一点就有一大半劲
    double topSpeedKmh = 40.0;      // 最高速度 km/h
    double topTaper = 1.0;          // 离最高速还差多少 m/s 时开始收油（让车速平滑贴近最高速）
    double throttleRise = 0.6;      // 油门从 0 到满的时间 s
    double throttleFall = 0.2;      // 松开油门后力度回落到 0 的时间 s
    double roll = 0.15;             // 滚动阻力（减速度）
    double air = 0.004;             // 空气阻力系数：减速度 = air·v²
    double brakeLight = 2.5;        // 轻刹（S）减速度
    double brakeLightRise = 0.3;    // 轻刹力度建立时间 s
    double brakeHard = 7.0;         // 急刹（空格）减速度
    double brakeHardRise = 0.08;    // 急刹力度建立时间 s
    double brakeRelease = 0.1;      // 松开刹车后力度回落时间 s
    double minTurnRadius = 2.5;     // 低速时的最小转弯半径 m
    double maxLatAccel = 4.0;       // 高速转弯时横向加速度的上限
    double steerRise = 0.3;         // 转向从 0 打满的时间 s
    double steerReturn = 0.4;       // 松开 A/D 后回正的时间 s
    double leanTau = 0.25;          // 倾角追随的等效时间常数 s（二阶临界阻尼，ω = 2/τ；斜坡输入时滞后与一阶 τ 相同）
    double leanRatio = 1.0;         // 倾角 = 物理倾角 × 这个比例（1 = 真实；见 T003 卡片）
    double boxHeight = 1.0;         // 保温箱中心离地高度 m
    double boxBack = 0.15;          // 保温箱中心在后轴后方多远 m

    double topSpeed() const { return topSpeedKmh / 3.6; }
    double baseSpeed() const { return baseSpeedKmh / 3.6; }
};

// 参数的元数据表（tuning 名、成员指针、范围、说明），场景用它统一登记和读取，避免名字写两遍
struct VehicleParamSpec {
    const char* key;  // tuning.json 里的名字，如 "ride.accel"
    double VehicleParams::*member;
    double min, max;
    const char* desc;
};
const std::vector<VehicleParamSpec>& vehicleParamSpecs();

struct VehicleControls {
    bool throttle = false, brake = false, hardBrake = false, left = false, right = false;
};

// 电瓶车：运动学自行车模型（不算轮胎力，直接由「曲率」决定怎么转）。
//
// 坐标：世界 Y 向上；朝向 heading=0 时车头朝 -Z，左转 heading 增大。
// 原点在后轮着地点。车身姿态 = 先绕世界 Y 转 heading（航向），再绕车身 Z 轴转 lean（φ>0 向左倒）。
// 纯计算类：不依赖 GL、不读 Tuning 单例，参数每步传入，便于单元测试和热重载。
class Vehicle {
public:
    struct State {
        glm::dvec3 pos{0.0};   // 后轮着地点（世界坐标）
        double heading = 0;    // 航向 ψ（弧度）
        double speed = 0;      // 车速 v（m/s，不倒车）
        double throttle = 0;   // 油门力度 0..1
        double brakeL = 0;     // 轻刹力度 0..1
        double brakeH = 0;     // 急刹力度 0..1
        double steer = 0;      // 转向量 -1..1（正 = 左）
        double lean = 0;       // 倾角 φ（弧度，正 = 向左倒）
        double leanRate = 0;   // 倾角速度 φ̇（rad/s）：二阶跟随的第二个状态（T003c）
        double longAccel = 0;  // 本步的纵向加速度 dv/dt（给日志看）
    };

    void reset(const glm::dvec3& pos = glm::dvec3(0.0), double heading = 0.0);
    void step(const VehicleControls& c, const VehicleParams& p, double dt);

    const State& state() const { return m_s; }
    // 车身姿态（世界）：R_y(heading)·R_z(lean)
    glm::dquat orientation() const { return orientationOf(m_s); }
    static glm::dquat orientationOf(const State& s);
    // 本步送给箱子的输入（箱子坐标系 = 车身坐标系，原点平移到箱子中心）
    const box::BoxInput& boxInput() const { return m_box; }
    // 当前允许的最大曲率 1/m：低速 1/R_min，高速时横向加速度趋近 maxLatAccel
    static double maxCurvature(double speed, const VehicleParams& p);
    // 满油门时电机能给的净加速度（已抵消阻力、未含接近最高速的收油）：
    //   v < v_b：launchAccel；v ≥ v_b：launchAccel·v_b/v（恒功率）
    static double motorAccel(double speed, const VehicleParams& p);

private:
    void updateBoxInput(const VehicleParams& p, double dt);

    State m_s;
    box::BoxInput m_box;
    // 箱子运动的差分历史：最近三步的箱子位置、上一步的角速度、上一步的姿态
    glm::dvec3 m_boxPos[3]{};
    glm::dvec3 m_prevAngVel{0.0};
    glm::dquat m_prevOrient{1, 0, 0, 0};
    int m_history = 0;  // 有效历史步数（复位后从 0 数起，不足时不做差分，避免尖峰）
};

}  // namespace ride
