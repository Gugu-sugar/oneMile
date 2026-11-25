#pragma once
#include <cstdint>
#include <functional>
#include <vector>

#include <glm/glm.hpp>

#include "core/rng.h"
#include "ride/city_gen.h"

namespace game {

// T013 订单与导航（纯逻辑，不碰 GL，可以单元测试）。原理见 docs/algorithms/navigation.md。
//
// 路网：城市的路口（点）是节点，路段（线）是边，边长 = 两个路口中心的距离。
// 导航的核心是「到目的地的距离场」：每单开始时从目的地出发跑一次 Dijkstra，得到每个路口到目的地的
// 最短距离 D(n)。之后每一步只做两件事：① 把车投到最近的路段（或所在的路口方块）上；
// ② 查表：剩余距离 = min(车到某一端的距离 + D(那一端))。车走到哪，路线就从哪算，偏离后不用专门重算。
//
// 坐标：世界 XZ 平面，二维点 glm::dvec2 存 (x, z)。航向约定同车辆：航向 0 车头朝 -Z，左转航向增大。

// 下一个动作
enum class Turn : std::uint8_t {
    Straight = 0,  // 直行（只在「前面没有要转的路口、目的地也不在这段路上」时出现，比如最后一段之前的长直路）
    Left = 1,
    Right = 2,
    UTurn = 3,     // 掉头：最近的路线在车身后面
    Arrive = 4,    // 目的地就在这段路前方
};
const char* turnName(Turn t);

struct RoadGraph {
    struct Edge {
        int to = -1;      // 另一端的节点
        int seg = -1;     // 走的是哪一段路（segs 的下标）
        double len = 0;   // m
    };
    struct Seg {
        int a = -1, b = -1;          // 两端节点
        glm::dvec2 pa{0.0}, pb{0.0}; // 两端路口中心
        double len = 0;              // m
        double width = 0;            // 车行道宽 m
        glm::dvec2 dir{0.0};         // a → b 的单位向量
    };
    std::vector<glm::dvec2> nodes;      // 路口中心
    std::vector<glm::dvec2> nodeHalf;   // 路口方块的半宽（x 方向，z 方向）m
    std::vector<std::vector<Edge>> adj;
    std::vector<Seg> segs;
};

// 由城市布局建路网：只取路口（出生点不是节点）
RoadGraph buildRoadGraph(const ride::CityLayout& L);

// 路网上的一个位置：在 seg 上、离 a 端 t 米；lateral = 偏离中线多少米（右手为正，以 a→b 方向看）
struct RoadPos {
    int seg = -1;
    double t = 0;
    double lateral = 0;
};
// 把世界里的一点投到最近的路段中线上
RoadPos projectToRoad(const RoadGraph& g, const glm::dvec2& p);
glm::dvec2 roadPoint(const RoadGraph& g, const RoadPos& rp);
// 点在哪个路口方块里（不在任何路口里返回 -1）
int junctionAt(const RoadGraph& g, const glm::dvec2& p);

// 车道上的候选点：起点和目的地都从这里抽
struct OrderSpot {
    RoadPos pos;             // 在哪段路上（lateral 为车道偏移）
    glm::dvec2 world{0.0};   // 世界坐标（光圈中心 / 起点）
    double heading = 0;      // 沿着这一侧车道正常行驶（右侧通行）时的航向
};
struct SpotParams {
    double junctionClear = 15.0;  // 离路口方块边至少多远 m
    double curbInset = 1.5;       // 离路缘多远 m（车道偏移 = 路宽/2 − 它）
    int perSide = 3;              // 每段路每一侧取几个点
};
// blocked(world) 为真的点去掉（场景用它避开减速带、坑洼、井盖）。结果的顺序只取决于路网，确定
std::vector<OrderSpot> orderSpots(const RoadGraph& g, const SpotParams& p,
                                  const std::function<bool(const glm::dvec2&)>& blocked = {});

// 到目的地的距离场
class DistanceField {
public:
    DistanceField() = default;
    DistanceField(const RoadGraph& g, const RoadPos& dest);
    double at(int node) const { return m_d[static_cast<size_t>(node)]; }
    const RoadPos& dest() const { return m_dest; }
    bool valid() const { return !m_d.empty(); }
    // 从路网上一点到目的地的最短距离（不管车头朝向），m
    double from(const RoadGraph& g, const RoadPos& p) const;

private:
    std::vector<double> m_d;
    RoadPos m_dest;
};

struct NavParams {
    double uturnPenalty = 30.0;    // 往车身后方走的额外代价 m（防止路段中点附近箭头来回跳）
    double straightDeg = 30.0;     // 进出方向夹角小于它算直行
    double uturnDeg = 150.0;       // 大于它算掉头
};

struct NavInfo {
    double remain = 0;         // 沿最短路线到目的地还有多远 m（不含掉头惩罚）
    Turn turn = Turn::Arrive;  // 下一个动作
    double turnDist = 0;       // 离下一个动作还有多远 m（掉头为 0；Arrive 为到目的地的距离）
    std::vector<glm::dvec2> route;  // 车 → 途经路口 → 目的地（调试视图画路线用）
};

// 每一步调用：车在 pos、车头 heading，给出剩余距离和下一个动作
NavInfo navigate(const RoadGraph& g, const DistanceField& df, const NavParams& p, const glm::dvec2& pos, double heading);

// 两个方向（单位向量，XZ）的转向分类。左右按航向约定：车头朝 -Z 时 -X 是左
Turn classifyTurn(const glm::dvec2& in, const glm::dvec2& out, const NavParams& p);
glm::dvec2 headingDir(double heading);
double dirHeading(const glm::dvec2& d);

// 一单的路线：起点、目的地、长度、时限
struct OrderPlan {
    OrderSpot start;
    OrderSpot dest;
    double routeM = 0;    // 从起点到目的地的最短路线 m
    double limitS = 0;    // 时限 s
};
struct OrderParams {
    double distMin = 600.0;     // 路线长度下限 m（design：600–800）
    double distMax = 800.0;
    double cruiseKmh = 25.0;    // 理想用时按这个车速算
    double limitFactor = 1.6;   // 时限系数（design 订单 1）
    double farFraction = 0.2;   // 下一单够不着 distMin 时，从最远的这么多比例里抽（D055）
};
double orderLimit(const OrderParams& p, double routeM);

// 第一单：起点和目的地一起抽（D055）。spots 为空时返回 false
class OrderPicker {
public:
    explicit OrderPicker(std::uint64_t seed) : m_rng(seed, kStream) {}
    static constexpr std::uint64_t kStream = 0x7013;  // 独立的随机数流：楼房、道路、路面事件都不受影响
    bool pickFirst(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p, OrderPlan& out);
    // 下一单：起点固定（车当前的位置和航向），只抽目的地
    bool pickNext(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p,
                  const glm::dvec2& startPos, double startHeading, OrderPlan& out);
    int ordersPicked() const { return m_count; }

private:
    // ahead = 只要「开局不用掉头」的目的地（第一单）
    bool pickDest(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p, const OrderSpot& start, bool ahead,
                  OrderPlan& out);
    core::Pcg32 m_rng;
    int m_count = 0;
};

}  // namespace game
