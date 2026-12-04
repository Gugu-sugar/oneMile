#pragma once
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "box/box_input.h"
#include "ride/collision.h"
#include "ride/rigid2d.h"
#include "ride/road_surface.h"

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

    // ---- 倾角动力学（T003b，leanModel = 1 时生效；见 docs/algorithms/vehicle-bicycle.md §2.6）----
    // 上面的 steerRise / steerReturn / leanTau / leanRatio 只对旧模型（leanModel = 0）有效
    double leanModel = 1.0;         // 0 = 倾角跟随（T003c）；1 = 倾角动力学（倒立摆 + 自稳转向）。D029
    double comHeight = 0.8;         // 等效摆长 h（车 + 人的重心高度）m：越大倒得越慢
    double pushTorque = 3.0;        // 压车：A/D 按满时给倾角的角加速度 rad/s²
    double pushLeanDeg = 18.0;      // 骑手想压到的倾角（度）：压到这里就不再使劲；0 = 纯力矩
    double pushRise = 0.25;         // 压车力度从 0 到满的时间 s
    double pushFall = 0.25;         // 松开后压车力度回落到 0 的时间 s
    double leanDamping = 4.0;       // 倾角阻尼 1/s
    double stableSpeedKmh = 12.0;   // 临界车速 v_c：以下越倒越歪，以上自己回正
    double selfSteerMax = 1.15;     // 自稳强度上限 s_max（≥1）：越大高速回正越快
    double leanLimitDeg = 35.0;     // 倾角到这里触发单脚撑地
    double walkSpeedKmh = 5.0;      // 这个车速以下双脚点地（随车速渐入），车不会自己倒
    double walkTau = 0.33;          // 双脚点地时把车扶正的时间常数 s
    double footTime = 1.5;          // 单脚撑地持续时间 s（期间油门和 A/D 无效）。D030
    double footBrake = 5.0;         // 单脚撑地时的自动减速度 m/s²
    double footTau = 0.6;           // 单脚撑地时把车扶正的时间常数 s（越小撑得越猛、箱子冲击越大）
    double footBoxScale = 0.3;      // 撑地期间箱子感到的水平晃动打几折（1 = 物理真实；人为减轻，D033）

    // ---- 碰撞（T011，D048；只在传了障碍物的场景里生效）----
    double crashSpeed = 2.0;        // 撞向墙的法向速度 ≥ 这个值算撞车（停车、锁定），否则算蹭墙 m/s
    double crashTime = 0.08;        // 撞车时箱子感到的减速持续多久 s（半正弦脉冲；越短冲击越猛）
    double crashLock = 3.0;         // 撞车后多久不能起步 s
    double scrapeKeep = 0.7;        // 蹭墙后车速保留的比例
    double scrapeTime = 0.04;       // 蹭墙时箱子冲击的持续时间 s
    // ---- 和汽车相撞（T016，D059；只在传了会动的障碍物的场景里生效）----
    double mass = 120.0;            // 玩家（人 + 电瓶车 + 箱子）的质量 kg
    double restitution = 0.2;       // 和汽车相撞的恢复系数 e（0 = 完全不弹，1 = 完全弹性）
    double slideDecel = 6.0;        // 被撞后滑行的减速度 m/s²（≈ 摩擦系数 0.6 × g）
    double carFriction = 0.5;       // 和汽车接触面的摩擦系数（切向冲量 ≤ 它 × 法向冲量）
    // ---- 推车挪位（T011，D046）----
    double pushBackKmh = 3.0;       // 推车后退的最快速度 km/h
    double pushAccel = 2.0;         // 推车速度变化的快慢 m/s²
    double pushTurnDeg = 60.0;      // 推车时原地转车头的最快角速度 °/s
    // ---- 悬挂和货架弹簧（T012，D039、D050；只在传了路面的场景里生效）----
    double suspHz = 2.0;            // 悬挂的固有频率 Hz（前后两端一样）
    double suspZeta = 0.6;          // 悬挂的阻尼比（修订 1：0.3 → 0.6，治「Q 弹」，D052）
    double shelfHz = 12.0;          // 货架弹簧的固有频率 Hz（箱子相对车架上下）
    double shelfZeta = 0.15;        // 货架弹簧的阻尼比（修订 1：0.05 → 0.15，落下后不再嗡嗡抖，D052）

    double topSpeed() const { return topSpeedKmh / 3.6; }
    double baseSpeed() const { return baseSpeedKmh / 3.6; }
    bool dynamicLean() const { return leanModel >= 0.5; }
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
    bool brakePressed = false;  // S 在这一步刚按下（T011：停稳后再按 S 进入推车模式）
};

// 车的碰撞外形（T011）：车身坐标系里的矩形，忽略倾角。取自 ride_flat 的占位造型：
// z 从保温箱后沿 +0.35 到前轮前沿 −1.45，宽 0.7 m。只是造型尺寸，不进 tuning
constexpr double kBodyBackZ = 0.35;
constexpr double kBodyFrontZ = -1.45;
constexpr double kBodyHalfWidth = 0.35;
// 悬挂的几何（T012）：前轮在车身 z = −kWheelBase，后轮在 z = 0；轮子半径。取自占位造型，不进 tuning
constexpr double kWheelBase = 1.2;
constexpr double kWheelRadius = 0.25;
constexpr int kSuspSubsteps = 4;  // 悬挂和货架每个物理步切几个子步（120 Hz × 4 = 480 Hz）

// 电瓶车：运动学自行车模型（不算轮胎力，直接由「曲率」决定怎么转）。
// 曲率从哪来有两种模型（VehicleParams::leanModel，D029）：
//   0 倾角跟随：A/D 直接定曲率，倾角追着「协调转弯」的角度走（T003 / T003c）
//   1 倾角动力学：A/D 是压车，倾角是一根倒立摆，曲率由倾角带出来；倒过头单脚撑地（T003b）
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
        double steer = 0;      // 转向量 -1..1（正 = 左）；倾角动力学模型里是「压车力度」
        double lean = 0;       // 倾角 φ（弧度，正 = 向左倒）
        double leanRate = 0;   // 倾角速度 φ̇（rad/s）：二阶跟随的第二个状态（T003c）
        double longAccel = 0;  // 本步的纵向加速度 dv/dt（给日志看）
        double curvature = 0;  // 本步的曲率 κ（1/m，正 = 左转）
        double footTimer = 0;  // > 0：正在单脚撑地，还剩多少秒（T003b）
        double brakeF = 0;     // 撑地时自动刹车的力度 0..1
        int footCount = 0;     // 复位以来撑地的次数
        // ---- T011 碰撞与推车 ----
        double crashTimer = 0;  // > 0：撞车锁定中，还剩多少秒（油门、A/D 无效）
        int crashCount = 0;     // 复位以来撞车的次数
        int scrapeCount = 0;    // 复位以来蹭墙的次数
        int contactEvent = 0;   // 这一步发生了什么：0 无，1 蹭墙，2 撞车
        double residualPen = 0; // 推出之后还剩的最大穿透 m（应当 ≈ 0，自测用）
        bool walking = false;   // 推车模式
        double pushSpeed = 0;   // 推车速度 m/s（沿车头方向，负 = 后退）。骑行车速 speed 仍然非负
        double pushTurn = 0;    // 推车转车头的力度 -1..1（渐变，避免角速度跳变）
        // ---- T012 悬挂（pos.y = 后端的高度 yR）----
        double pitch = 0;       // 俯仰 θ（弧度，车头抬起为正）
        double suspYF = 0, suspVF = 0;  // 车身前端的高度 m、竖直速度 m/s（静平衡时等于前轮接触高度）
        double suspYR = 0, suspVR = 0;  // 车身后端
        double roadF = 0, roadR = 0;    // 前后轮的接触高度 w m（轮子半径包络之后）
        bool airF = false, airR = false;  // 这一端的轮子离地了（悬挂只能推、推不动了）
        double shelfU = 0, shelfV = 0;  // 货架弹簧：箱子相对车架的位移 m、速度 m/s（沿箱子 y，0 = 静平衡）
        double shelfAcc = 0;            // 这一步货架给箱子额外的竖直加速度 m/s²
        RoadFeature feature = RoadFeature::None;  // 前后轮压着什么（前轮优先，给 CSV 看）
        // ---- T016 和汽车相撞（D059）----
        glm::dvec2 slideVel{0.0};  // 被撞后的滑行速度（世界 XZ）m/s：每步按 slideDecel 匀减到 0，车头方向不变
        int hitMover = -1;         // 这一步刚撞上的汽车 MovingObb::id（−1 = 没有）
        int carHitEvent = 0;       // 这一步和汽车：0 无，1 轻碰，2 撞车
        int carHitCount = 0;       // 复位以来和汽车相撞（交换了动量）的次数
        // ---- T017 和占道杂物相撞（双向：杂物被撞开、打转，D065）----
        int hitBody = -1;          // 这一步刚撞上的杂物编号（DynBodies::bodies 的下标，−1 = 没有）
        int clutterHitEvent = 0;   // 这一步和杂物：0 无，1 轻碰，2 撞车（按玩家自己的 |Δv| 判，默认假设 6）
        int clutterHitCount = 0;   // 复位以来「刚碰上」杂物的次数
        double clutterDv = 0;      // 最近一次刚碰上杂物时玩家的 |Δv| m/s（给 CSV 和自测看）
    };

    void reset(const glm::dvec3& pos = glm::dvec3(0.0), double heading = 0.0);
    // obstacles：这一步要检查碰撞的障碍物（T011）。nullptr = 不检查（旧场景），行为和 T011 之前逐位相同
    // road：路面高度（T012）。nullptr = 平地、不做悬挂和货架弹簧（旧场景），行为和 T012 之前逐位相同
    // movers：会动、有质量的障碍物（T016：汽车，D059）。nullptr = 没有，行为和 T016 之前逐位相同
    // bodies：会被撞开的刚体（T017：占道杂物）。可写：玩家撞上时直接改它们的速度和位置（双向）。
    //         nullptr = 没有，行为和 T017 之前逐位相同
    void step(const VehicleControls& c, const VehicleParams& p, double dt, const std::vector<Aabb2>* obstacles = nullptr,
              const RoadSurface* road = nullptr, const std::vector<MovingObb>* movers = nullptr,
              DynBodies* bodies = nullptr);
    // 冲量法（T016，D059）：质量 m、速度 u 的玩家和质量 M、速度 V 的汽车沿法线 n（从车指向玩家）相撞，mu 是切向摩擦系数，
    // 返回玩家碰后的速度 u'。两边不在靠近（(u − V)·n ≥ 0）时原样返回。纯函数，单元测试手算用
    static glm::dvec2 impulseResponse(const glm::dvec2& u, double m, const glm::dvec2& V, double M, const glm::dvec2& n,
                                      double e, double mu = 0.0);
    // 只给测试场景用（T012 road_test）：设一个定速。之后每一步的纵向计算结束后，车速直接设成 v；
    // 传负数取消。游戏场景不调用
    void overrideSpeed(double v) { m_speedOverride = v; }
    // 货架弹簧推进一个物理步（T012，公式见 vehicle.cpp stepShelf）：u、v 原地更新，返回这一步的平均加速度 ü。
    // 写成静态函数是为了单元测试能单独测它的固有频率
    static double integrateShelf(double& u, double& v, double ePrev, double e, double hz, double zeta, double dt);
    // 车在当前位置的碰撞外形（世界 XZ）
    static Obb2 bodyObb(const State& s);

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
    void stepSteerFollow(const VehicleControls& c, const VehicleParams& p, double dt);   // leanModel = 0
    void stepSteerDynamic(const VehicleControls& c, const VehicleParams& p, double dt);  // leanModel = 1
    void updateBoxInput(const VehicleParams& p, double dt);

    State m_s;
    box::BoxInput m_box;
    // 箱子运动的差分历史：最近三步的箱子位置、上一步的角速度、上一步的姿态
    glm::dvec3 m_boxPos[3]{};
    glm::dvec3 m_prevAngVel{0.0};
    glm::dquat m_prevOrient{1, 0, 0, 0};
    int m_history = 0;  // 有效历史步数（复位后从 0 数起，不足时不做差分，避免尖峰）
    double m_footImpulse = 0;  // 本步触发撑地时的冲击强度（m/s），写进 BoxInput.impulse 后清零

    // ---- T011 碰撞 ----
    void resolveCollisions(const VehicleParams& p, const std::vector<Aabb2>& obstacles);
    bool m_inContact = false;     // 上一步是否贴着障碍物（只在「刚碰上」的那一步判撞车 / 蹭墙）
    // ---- T016 汽车 ----
    void resolveMovers(const VehicleParams& p, const std::vector<MovingObb>& movers);
    void startPulse(const glm::dvec2& dv, double pulseT);
    std::vector<int> m_moverTouching;  // 上一步贴着的汽车 id（只在刚碰上那一步交换动量，D061）
    // ---- T017 杂物 ----
    void resolveBodies(const VehicleParams& p, DynBodies& db);
    std::vector<int> m_bodyTouching;   // 上一步贴着的杂物编号（刚碰上才给冲击脉冲，一直贴着只推着走）
    int m_linSkip = 0;            // 接下来几步不做线加速度的差分（轨迹在碰撞那一步有折角，差分会出尖峰）
    glm::dvec3 m_pulseDv{0.0};    // 冲击脉冲：总速度变化（世界坐标）
    double m_pulseT = 0;          // 脉冲总时长 s
    double m_pulseAge = 0;        // 脉冲已经进行了多久 s（≥ m_pulseT 表示没有脉冲）
    double m_crashImpulse = 0;    // 本步撞车的 |Δv|，写进 BoxInput.impulse 给 CSV 看

    // ---- T012 悬挂和货架 ----
    void stepSuspension(const VehicleParams& p, double dt, const RoadSurface& road, const glm::dvec3& pos0, double heading0);
    void stepShelf(const VehicleParams& p, double dt, double e);
    bool m_roadActive = false;   // 这一步有路面（决定 updateBoxInput 里做不做货架）
    bool m_suspInit = false;     // 悬挂已经按第一步的路面放到静平衡
    double m_shelfEPrev = 0;     // 上一步货架的激励 e（一步之内线性插值）
    double m_speedOverride = -1; // 测试定速（< 0 = 不用）
};

}  // namespace ride
