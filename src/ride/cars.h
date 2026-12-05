#pragma once
#include <cstdint>
#include <functional>
#include <vector>

#include <glm/glm.hpp>

#include "core/rng.h"
#include "ride/city_gen.h"
#include "ride/collision.h"
#include "ride/traffic.h"

namespace ride {

// 车流（T016，D060、D061）：纯数据 + 纯计算，不碰 GL，可以单元测试。算法见 docs/algorithms/car-following.md。
//
// 车道图：每段大路两个方向各一条「路段车道」（直线，车的中线离道路中线 laneOffset），
// 路口里用「连接段」把进来的车道接到出去的车道：直行是直线，右转和地图四角 L 形弯的左转是四分之一圆。
// 每段都能按弧长 s 求位置和朝向。车只在大路上开（D060 ①），大路 × 小路的路口只直行，
// 大路 × 大路的路口直行或右转，不左转（D060 ④）。
//
// 每辆车每个物理步：IDM 跟车（前方障碍取最近的：前车、要停的停止线、横向有车的路口入口、挡路的玩家），
// 加速度限制在 [−brakeMax, aMax]，再沿路线前进。
//
// 坐标：世界 XZ，二维点 glm::dvec2 存 (x, z)。右侧通行，车头方向 n 的右手边 r = (−n.z, n.x)（和 T015 一致）。

struct CarParams {
    bool enabled = true;
    int count = 40;              // 全城多少辆（D060 ②）
    double lengthM = 4.5;        // 车长 m（碰撞盒；场景用 dream car 网格的包围盒覆盖）
    double widthM = 2.0;         // 车宽 m
    double laneOffset = 2.5;     // 车的中线离道路中线 m（D060 ③）
    double vMinKmh = 25.0;       // 巡航车速范围 km/h（每辆车随机，D060 ②）
    double vMaxKmh = 32.0;
    double aMax = 1.5;           // IDM 最大加速度 m/s²
    double bComf = 2.5;          // IDM 舒适减速度 m/s²
    double s0 = 2.0;             // IDM 最小间距 m（停下来时和前车隔多远）
    double timeGap = 1.2;        // IDM 安全时距 T s
    double stopGap = 0.8;        // 停在停止线前多远 m
    double brakeMax = 6.0;       // 最大刹车 m/s²（D060 ⑥）
    double turnLat = 2.5;        // 转弯时允许的横向加速度 m/s²（决定弯道限速 √(turnLat·R)）
    double yellowDecel = 3.0;    // 黄灯：能用这个减速度停在线前就停，否则过（D060 ⑤）
    double reactS = 0.4;         // 发现玩家挡路后多久才反应 s（D060 ⑥）
    double hitStopS = 3.0;       // 撞了玩家以后自己停多久 s（D059）
    double straightProb = 0.6;   // 大路 × 大路的路口直行的概率（其余右转，D060 ④）
    double lookahead = 60.0;     // 往前看多远找前车 m
    double playerLook = 40.0;    // 往前看多远找玩家 m
    double mass = 1200.0;        // kg（D059）
    double spawnGap = 15.0;      // 开局两车至少隔多远 m
    double playerClear = 20.0;   // 开局离玩家起点至少多远 m
    bool operator==(const CarParams&) const = default;
};

// 路线上的一段：路段车道（直线）或路口里的连接段（直线或四分之一圆）
struct CarPiece {
    enum class Kind : std::uint8_t { Lane, Straight, Right, Left };
    Kind kind = Kind::Lane;
    glm::dvec2 a{0.0}, b{0.0};  // 起点、终点（直线）
    glm::dvec2 center{0.0};     // 圆心（弯道）
    double radius = 0.0;
    double angle0 = 0.0;        // 起点相对圆心的角（atan2(z, x)）
    double sweep = 0.0;         // 扫过的角（带符号，±π/2）
    double length = 0.0;
    // 路段车道：
    int junctionTo = -1;        // 开向哪个路口（CityLayout::points 下标）
    int approach = -1;          // 那个路口对这个方向的红绿灯（TrafficLights::approaches 下标；−1 = 没灯）
    double stopS = 0.0;         // 停止线在这段上的弧长位置（有灯时）
    std::vector<int> outs;      // 可以接哪些连接段（下标）
    // 连接段：
    int from = -1, to = -1;     // 从哪条车道来、到哪条车道去
    int junction = -1;          // 在哪个路口里
    LightAxis axis = LightAxis::X;  // 进路口时沿哪个方向走（判断「横向有车」用）
    bool corner = false;        // 在地图四角的 L 形弯里：两个方向的路线不相交（一进一出、各走各的车道），不用互相等

    glm::dvec2 pos(double s) const;
    glm::dvec2 dir(double s) const;  // 单位朝向
    bool isLane() const { return kind == Kind::Lane; }
};

// IDM（Treiber 2000）：自己车速 v、期望车速 v0、离前方障碍的净距离 gap、比前方快多少 dv，给出加速度。
//   a = aMax · [1 − (v/v0)⁴ − (s*/gap)²]，s* = s0 + max(0, v·T + v·dv / (2√(aMax·b)))
// 没有障碍时传 gap = +∞（只剩自由加速项）。返回值不限幅
double idmAccel(double v, double v0, double gap, double dv, const CarParams& p);

struct Car {
    int id = -1;
    int piece = -1;          // 在哪一段
    double s = 0.0;          // 车中心在这一段上的弧长位置
    double v = 0.0;          // 车速 m/s
    double v0 = 0.0;         // 巡航车速 m/s
    double accel = 0.0;      // 这一步的加速度（刹车灯看它）
    int nextConn = -1;       // 在路段车道上时：到路口打算走哪个连接段
    int yellow = 0;          // 这条车道上对黄灯的决定：0 未定，1 停，2 过
    double seenPlayer = 0.0; // 玩家已经挡在路上多久 s
    double hitTimer = 0.0;   // > 0：撞了玩家，停着
    int color = 0;           // 漆色编号（画面用）
    double travelled = 0.0;  // 累计开了多远 m（测试用）
    core::Pcg32 rng;         // 自己的随机数流：路口怎么走（更新顺序不影响谁抽到什么）
    bool braking() const { return accel < -0.5 || v < 0.1; }  // 刹车灯：在减速，或者停着
};

// 玩家在车流眼里的样子（上一步结束时）
struct PlayerView {
    Obb2 box;
    glm::dvec2 vel{0.0};
    bool present = true;
};

class CarTraffic {
public:
    // 建车道图并撒车（Pcg32(seed, 58)）。lights 用来找每条车道的停止线；playerStart 附近不撒车
    void build(const CityLayout& city, const TrafficLights& lights, const CarParams& p, std::uint64_t seed,
               const glm::dvec2& playerStart);
    // 推进一步：t 是这一步结束时的场景时间（读灯色），player 是玩家上一步结束时的状态。
    // extra（T018，D072）：别的模块要车让的障碍——给一辆车（这一步更新前的状态），返回它前保险杠到要停下的地方
    // 沿路线的距离 m（没有返回 +∞）。按「停着的车」处理（IDM，前方速度 0）。nullptr 时和 T017 逐位相同
    using ExtraGap = std::function<double(const Car&)>;
    void step(double dt, double t, const TrafficLights& lights, const PlayerView& player, const ExtraGap* extra = nullptr);
    // 沿车的路线取一个点（T018 让行规则用）：along = 离车中心多远（可以为负，到车尾为 −长度/2）。
    // 路线只看到当前这段和已经决定的后两段（同 gapToLeader）；超出时返回 false
    bool routePoint(const Car& c, double along, glm::dvec2& pos) const;
    // 玩家撞上了这辆车（MovingObb::id = Car::id）：停 hitStopS 秒
    void onHit(int carId);

    const CarParams& params() const { return m_p; }
    const std::vector<CarPiece>& pieces() const { return m_pieces; }
    const std::vector<Car>& cars() const { return m_cars; }
    glm::dvec2 carPos(const Car& c) const { return m_pieces[static_cast<size_t>(c.piece)].pos(c.s); }
    glm::dvec2 carDir(const Car& c) const { return m_pieces[static_cast<size_t>(c.piece)].dir(c.s); }
    Obb2 carObb(const Car& c) const;
    // 给 Vehicle::step 的会动的障碍物
    void movers(std::vector<MovingObb>& out) const;
    // 所有车的位置、车速的哈希（FNV-1a，CSV 用来查确定性）
    std::uint64_t hash() const;
    // 「横向有车」：路口 j 里有没有沿 axis 以外方向走的车
    // committed = true 时，已经越过自己停止线、正要进路口的横向车也算（还在停止线前的车用这个，见 step ③）
    bool junctionBusy(int junction, LightAxis axis, int exceptCar, bool committed = false) const;

private:
    void chooseNext(Car& c);
    double gapToLeader(const Car& c, double& leaderV) const;
    double gapToPlayer(const Car& c, const PlayerView& pl, double& plV) const;

    CarParams m_p;
    std::vector<CarPiece> m_pieces;
    std::vector<Car> m_cars;
};

}  // namespace ride
