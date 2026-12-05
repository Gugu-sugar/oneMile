#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "core/rng.h"
#include "ride/cars.h"
#include "ride/city_gen.h"
#include "ride/collision.h"
#include "ride/rigid2d.h"
#include "ride/traffic.h"

namespace ride {

// 外卖骑手群（T018，D038、D070–D072、D074）：纯数据 + 纯计算，不碰 GL，可以单元测试。
//
// 触发（D070：按距离判定；D074：每个路口都可能出）：玩家骑向任何一个路口，离横向路中线的距离第一次小于
//   triggerM 的那一步掷骰。出了以后分三种（Swarm::mode）：
//     0 闯红灯：路口有灯、玩家这边绿（或黄）→ 骑手闯红灯冲出（要求整群过完之前横向一直是红灯）
//     1 按灯横穿：路口有灯、玩家这边红 → 骑手按他们的绿灯正常横穿（玩家停下等没事，闯红灯就会撞上）
//     2 无灯：路口没有灯 → 骑手不减速直接横穿
//   人数和列数按横路的宽度：大路一群 countMin–countMax 人，小路 countMinorMin–countMinorMax 人。
//   掷骰每次固定从主流（stream 61）取 9 个 32 位数，不管出没出、出几个人，改参数不会让后面的结果整体错位。
// 生成（D070：在视野外）：骑手沿横向的路骑，路线是和路平行的直线（一列一条）。领头骑手离冲突点 P 的距离
//     L = (D + camBack)·tan θ + offscreenM
//   D 是玩家到 P 的距离，camBack 是相机在车后多远，θ 是骑行画面的水平半视角（固定值，不读渲染时的相机）。
//   骑手车速 v = v玩家 × L / D（限制在 vMin–vMax）：玩家保持车速时和领头骑手同时到 P。
// 每一步：IDM（同一列的前车、挡路的玩家、要让的汽车）→ 沿直线前进 → 走远了、看不到了就删掉。
// 和汽车谁让谁：双方往前预测，找最早叠在一起的时刻；车停得住就车让、停不住就骑手让（cross()）。
//
// 坐标：世界 XZ，二维点 glm::dvec2 存 (x, z)。每一群有自己的路口中心 C、行进方向 d、右手方向 r = (−d.y, d.x)，
// 骑手的位置 = C + d·x + r·lat（x 是沿路的坐标，lat 是离横向路中线多远，正 = 骑手的右手边）。

struct SwarmParams {
    bool enabled = true;
    double prob = 0.35;           // 每次接近一个路口时出骑手群的概率（D074：每个路口都掷骰；D075：人定 0.35）
    double cooldownS = 20.0;      // 出过一群后多久内不再出 s（D074：25 → 20）
    double triggerM = 45.0;       // 离横向路中线多远时掷骰 m（D070）
    double viewHalfDeg = 40.0;    // 骑行画面的水平半视角（度，D070；默认窗口 1200 × 900、垂直 60° → 37.6°，再留一点）
    double camBackM = 5.0;        // 相机在车后多远 m（场景从 cam.distance 读）
    double offscreenM = 3.0;      // 生成点再往视野外多推多远 m
    double minPlayerKmh = 10.0;   // 玩家车速低于这个不出 km/h
    int countMin = 5, countMax = 9;  // 横路是大路时每群几个人（默认假设 4）
    int colsMin = 2, colsMax = 3;    // 横路是大路时排几列
    int countMinorMin = 2, countMinorMax = 4;  // 横路是小路时每群几个人（D074：按路宽定人数）
    int colsMinorMin = 1, colsMinorMax = 2;    // 横路是小路时排几列
    double colSpacing = 1.1;      // 列与列的横向间距 m
    double gapMin = 2.0, gapMax = 4.0;  // 同一列前后两人之间的空隙 m
    double vMinKmh = 20.0, vMaxKmh = 32.0;  // 骑手车速范围 km/h（D070）
    double jitter = 0.03;         // 每人车速在领头骑手上下抖多少（比例）
    double lengthM = 1.8, widthM = 0.7;  // 骑手（人 + 车 + 箱子）的碰撞盒
    double carLaneOuterM = 3.5;   // 大路上汽车车身最外侧离路中线多远 m（场景按 cars.lane_offset + cars.width_m / 2 给）
    double carClearM = 0.45;      // 骑手离汽车车身最外侧至少多远 m
    double curbClearM = 0.15;     // 骑手离路缘至少多远 m
    // IDM（骑手比汽车莽：反应慢、刹车弱，默认假设 5）
    double aMax = 2.0, bComf = 3.0, s0 = 1.0, timeGap = 0.6, brakeMax = 5.0;
    double reactS = 0.6;          // 发现玩家挡路后多久才刹 s
    double playerLook = 30.0;     // 往前看多远找玩家 m
    double hitStopS = 2.0;        // 被玩家撞了停多久 s
    double mass = 120.0;          // kg（默认假设 7）
    double despawnAfterM = 40.0;  // 过了 P 多远、并且看不到了就消失 m
    double despawnHardM = 120.0;  // 过了 P 多远不管看不看得到都消失 m
    double stallDespawnS = 15.0;  // 停着超过多久、并且看不到了就消失 s
    double yieldHorizonS = 2.5;   // 让行规则往前预测多久 s
    double yieldMarginM = 0.4;    // 让行规则判「叠在一起」时两边各加的余量 m
    bool operator==(const SwarmParams&) const = default;
};

// 一个人看不看得到：相机在玩家正后方 camBack 处、朝车头方向，只比水平角度（D070）
bool outOfView(const glm::dvec2& q, const glm::dvec2& playerPos, const glm::dvec2& fwd, double camBack, double halfAngleRad);

struct Rider {
    int uid = -1;            // 编号（一局里递增，不重复；MovingObb::id = kIdBase + uid）
    int swarm = -1;          // 属于哪一群（Swarm::id）
    int col = 0;             // 第几列（同一列前后跟车）
    double x = 0.0;          // 沿路坐标 m（相对路口中心，沿行进方向）
    double lat = 0.0;        // 离横向路中线多远 m
    double v = 0.0, v0 = 0.0;
    double accel = 0.0;
    double travelled = 0.0;  // 累计骑了多远 m（蹬车的踏板转角由它算，T018 第二阶段）
    double hitTimer = 0.0;   // > 0：被玩家撞了，停着
    double seenPlayer = 0.0; // 玩家挡在前面多久了 s
    double stallS = 0.0;     // 停着多久了 s
    int color = 0;           // 配色编号（画面用）
};

struct Swarm {
    int id = -1;
    int light = -1;            // 哪个有灯路口（TrafficLights::lights 下标；没灯 −1）
    int approach = -1;         // 玩家来的那个方向（TrafficLights::approaches 下标；没灯 −1）
    int junc = -1;             // 哪个路口 + 来车方向（RiderSwarm 内部的路口表下标）
    int mode = 0;              // 0 闯红灯，1 按灯横穿（玩家这边红），2 无灯路口（D074）
    glm::dvec2 center{0.0};    // 路口中心 C
    glm::dvec2 dir{1.0, 0.0};  // 骑手的行进方向 d
    glm::dvec2 right{0.0, 1.0};
    double xP = 0.0;           // 冲突点 P 的沿路坐标
    double D = 0.0;            // 生成时玩家到 P 的距离 m
    double L = 0.0;            // 领头骑手生成点到 P 的距离 m
    double vLead = 0.0;        // 领头骑手车速 m/s
    double tP = 0.0;           // 生成时的场景时间 + 预计到 P 的时间 s（玩家保持车速）
    double xEnd = 0.0;         // 路线终点（沿路坐标）：骑到这里就消失，= min(P + despawnHardM, 前方障碍前)（D076）
    int side = 0;              // 0 = 从玩家左边来，1 = 从右边来
    int count = 0;
    std::vector<double> cols;  // 每列的 lat
};

// 最近一次掷骰的结果（测试和日志用）
enum class TriggerResult : int {
    None = 0,      // 还没掷过
    Spawned,       // 出了
    Disabled,      // swarm.enabled = 0（不掷骰）
    Dice,          // 骰子没中
    Cooldown,      // 冷却中
    TooSlow,       // 玩家太慢
    NotGreen,      // 玩家这边不是绿灯（D074 以后不再出现：红灯时骑手按灯横穿）
    Angle,         // 车头和来车方向夹角太大
    NoTime,        // 剩下的绿灯不够这一群过完路口
    NoPath,        // 两侧都没有不碰杂物、不出地图的路线
};
const char* triggerResultName(TriggerResult r);

struct TriggerLog {
    TriggerResult result = TriggerResult::None;
    int approach = -1;   // 有灯路口的来车方向（没灯 −1）
    int junc = -1;       // 路口表下标
    int mode = -1;       // 出了的话是哪一种（Swarm::mode）
    double t = 0.0;
    double D = 0.0, L = 0.0, vLead = 0.0, playerV = 0.0;
};

class RiderSwarm {
public:
    static constexpr int kIdBase = 1000000;  // MovingObb::id ≥ 它的是骑手（汽车是 0 起的编号）

    // 每一局开始（或参数变了）调一次：主流 Pcg32(seed, 61)，清空所有骑手
    void build(const CityLayout& city, const SwarmParams& p, std::uint64_t seed);
    // R 重来、Enter 下一单：清空骑手和冷却（随机数流接着往下走，回放照样可复现）
    void clear();

    // 推进一步（这一步汽车已经走完）：IDM → 前进 → 消失。player 是玩家上一步结束时的样子
    void step(double dt, const PlayerView& player, const glm::dvec2& playerPos, const glm::dvec2& playerFwd,
              const CarTraffic* cars);
    // 触发检查（每步，在 step 之后）：pos、fwd、speed 是玩家上一步结束时的位置（车身中心）、车头方向、车速。
    // statics 是楼、墙、灯杆、路边摊；bodies 是杂物（骑手的路线要避开它们）。t 是这一步结束时的场景时间
    void checkTrigger(double t, const TrafficLights& lights, const glm::dvec2& pos, const glm::dvec2& fwd, double speed,
                      const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies);
    // 测试用：不掷骰、不看灯，直接在 light 路口的 side 一侧按给定的 D、玩家车速生成一群（count 人、cols 列）。
    // 成功返回 true
    bool forceSpawn(double t, const TrafficLights& lights, int approach, int side, double D, double playerV, int count,
                    int cols, std::uint32_t subSeed, const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies);
    // 玩家撞上了骑手（MovingObb::id − kIdBase）。playerDv = 玩家这次碰撞的速度变化（碰后 − 碰前），playerMass = 玩家质量：
    // 按动量守恒 m玩家·Δv玩家 + m骑手·Δv骑手 = 0 算出骑手碰后的速度，骑手不转向（D071 ④），只保留沿自己车头的分量
    // （不超过碰前、不倒车），然后停 hitStopS 秒。不给 playerMass（= 0）时只停、不改车速（旧行为，单元测试用）
    void onHit(int uid, const glm::dvec2& playerDv = glm::dvec2(0.0), double playerMass = 0.0);

    // 汽车那边的让行（CarTraffic::step 的 extra）：这辆车要为哪个骑手停、停在多远（没有 +∞）
    double carGap(const CarTraffic& cars, const Car& c) const;

    // 追加到会动的障碍物列表（排在汽车后面；crashByDv = true）
    void appendMovers(std::vector<MovingObb>& out) const;

    const SwarmParams& params() const { return m_p; }
    const std::vector<Rider>& riders() const { return m_riders; }
    const std::vector<Swarm>& swarms() const { return m_swarms; }
    const Swarm* swarmOf(const Rider& r) const;
    glm::dvec2 riderPos(const Rider& r) const;
    glm::dvec2 riderDir(const Rider& r) const;
    Obb2 riderObb(const Rider& r) const;
    int events() const { return m_events; }       // 累计出了几群
    int rolls() const { return m_rolls; }         // 累计掷了几次骰
    const TriggerLog& lastTrigger() const { return m_last; }
    std::uint64_t hash() const;                   // 全体骑手位置、车速的哈希（确定性检查）

    // 一对（骑手，汽车）的让行判断：双方用同一个函数（T018 计划 §4）
    struct Cross {
        bool conflict = false;
        bool carCanStop = false;  // 车停得住 → 车让
        double carGap = 0.0;      // 车前保险杠到冲突区入口（沿车的路线）m
        double riderGap = 0.0;    // 骑手前沿到冲突区入口（沿骑手路线）m
    };
    Cross cross(const CarTraffic& cars, const Car& c, const Rider& r) const;

private:
    // 路口表（D074）：每个路口每个有路段的来车方向一条，按 CityLayout::points 的顺序（和灯无关）
    struct Junc {
        int point = -1;
        glm::dvec2 center{0.0}, n{0.0};  // 路口中心、进路口的方向
        double halfW = 0.0;              // 玩家这条路车行道的半宽
        double halfAlong = 0.0;          // 沿 n 路口方块的半边长 = 横路车行道的半宽
        glm::dvec2 right() const { return {-n.y, n.x}; }
    };
    int juncAhead(const glm::dvec2& pos, const glm::dvec2& fwd) const;
    int lightApproachOf(const TrafficLights& lights, int junc) const;  // 这个路口方向的灯（没灯 −1）
    bool spawn(double t, const TrafficLights& lights, int junc, int side, const glm::dvec2& pos,
               const glm::dvec2& fwd, double playerV, int count, int cols, std::uint32_t subSeed,
               const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies, TriggerLog& log, bool checkTime);
    // 这一列在 [x0, x1] 里、P 前后各能空出多远（D076）：back = P 后方最近障碍的末端，front = P 前方最近障碍的起点
    // （都是沿路坐标，骑手中心再各让半个车长）；有障碍压在 xP 上返回 false
    bool laneFree(const Swarm& sw, double lat, double x0, double x1, double xP, const std::vector<Aabb2>* statics,
                  const std::vector<Body2>* bodies, double& back, double& front) const;
    bool carYields(int uid, int carId, bool fallback) const;

    SwarmParams m_p;
    double m_majorW = 14.0;
    std::vector<Junc> m_juncs;
    core::Pcg32 m_rng;
    std::vector<Rider> m_riders;
    std::vector<Swarm> m_swarms;
    int m_nextUid = 0, m_nextSwarm = 0;
    int m_events = 0, m_rolls = 0;
    double m_cooldownUntil = -1e9;
    TriggerLog m_last;
    // 触发：正在接近哪个停止线、上一步离横向路中线多远（只在「跨过 triggerM」那一步掷骰）
    int m_trackJunc = -1;
    double m_prevDc = 0.0;
    glm::dvec2 m_prevPos{0.0};
    bool m_hasPrev = false;
    // 让行的决定：一对（骑手，汽车）第一次判出冲突时记下谁让，之后两边都读它，直到冲突消失
    struct Decision {
        int uid = -1, car = -1;
        bool carYields = false;
        bool seen = false;
    };
    std::vector<Decision> m_decisions;
};

}  // namespace ride
