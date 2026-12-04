#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "ride/collision.h"
#include "ride/rigid2d.h"

namespace ride {

struct CityLayout;
class RoadSurface;

// T017 占道杂物（design「骑行与城市 · 城市」「路上事件 · 占道杂物」，D059、D064、D065）。纯数据和纯计算，可以单元测试。
//   · 摆放：generateClutter()，按道路等级的密度，在路缘带上随机摆「一组」杂物；同一种子结果相同
//   · 运动：ClutterWorld，会动的杂物是二维刚体（ride/rigid2d），被玩家、汽车、彼此撞开、打转，靠地面摩擦停下
//   · 路边摊不动，交给碰撞体（和楼一样按 D048 判轻重）

enum class ClutterKind : std::uint8_t { Bike, Cone, Barrier, Stall, Stool, Carton, Bin, Bag };
constexpr int kClutterKinds = 8;
const char* clutterKindName(ClutterKind k);

enum class ClutterGroup : std::uint8_t { Bikes, Works, Stall, Bins, Cartons };
constexpr int kClutterGroups = 5;

// 造型尺寸（长 × 宽 × 高 m，长边沿刚体的 fwd）。只是造型，不进 tuning（和车身尺寸一样，T011）。
// 纸箱的尺寸每个随机（见 clutter.cpp），这里是它的上限；路边摊的尺寸含遮阳棚
struct ClutterShape {
    double len, wid, height;
};
ClutterShape clutterShape(ClutterKind k);

struct ClutterParams {
    bool enabled = true;
    double minorGroups = 2.0;  // 小路每段平均几组（两侧合计；1.2 → 2.0，人定，D069）
    double majorGroups = 0.4;  // 大路每段平均几组
    std::array<double, kClutterGroups> groupWeight{0.30, 0.15, 0.15, 0.20, 0.20};  // 单车排、施工区、路边摊、垃圾点、纸箱堆
    int bikeMin = 2, bikeMax = 6;
    int binMin = 2, binMax = 4;
    int cartonMin = 2, cartonMax = 6;
    // 每种杂物的质量 kg 和滑行减速度 m/s²（路边摊不动，两项都不用）。纸箱的质量按体积在 cartonMassMin..mass 之间
    std::array<double, kClutterKinds> mass{15.0, 3.0, 40.0, 0.0, 1.0, 3.0, 20.0, 3.0};
    std::array<double, kClutterKinds> decel{4.0, 5.0, 5.0, 0.0, 5.0, 5.0, 3.0, 8.0};
    double cartonMassMin = 1.0;
    double restitution = 0.2;  // 恢复系数 e
    double friction = 0.5;     // 切向库仑摩擦系数
    double spinDecel = 8.0;    // 转动减速度 rad/s²
    // 避让（默认假设 4）
    double junctionClear = 6.0;  // 离路口方块边
    double spawnClear = 20.0;    // 离出生点
    double spotClear = 6.0;      // 离要避开的点（delivery 当前这一单的起点、目的地）
    double eventClear = 3.0;     // 离减速带、坑洼、井盖
    double groupGap = 2.0;       // 同一侧相邻两组的间隔
    double minFree = 3.0;        // 每个横截面至少留的通路宽
    double laneBand = 3.4;       // 大路上：离中线这么近的地方是车道带，杂物不伸进来
    // 小路中间（D068，Q44 选 A）：小路上的单车排、施工区、纸箱堆摆在路中间附近，路边摊、垃圾点仍贴路缘
    bool minorMiddle = true;
    double midFree = 2.5;        // 摆在中间的组，两侧各至少留多宽 m
    double midJitter = 1.0;      // 组中心偏离中线最多多少 m（再按 midFree 收紧）
    bool operator==(const ClutterParams&) const = default;
};

struct ClutterItem {
    ClutterKind kind = ClutterKind::Cone;
    ClutterGroup group = ClutterGroup::Bikes;
    int groupId = 0;             // 第几组（全城编号）
    std::uint8_t variant = 0;    // 颜色等外观变体（渲染层按种类解释）
    double len = 0, wid = 0, height = 0;  // 这一件的尺寸 m（纸箱每个不同）
    bool middle = false;         // 这一组摆在小路中间（D068），否则贴路缘
};

// 路边摊：静态，碰撞体是 AABB（路都是轴对齐的，摊子沿路摆）
struct ClutterStall {
    Aabb2 box;
    double yaw = 0.0;            // 摊子正面（朝路）的方向，画的时候用
    std::uint8_t variant = 0;    // 遮阳棚颜色
    int groupId = 0;
};

struct ClutterLayout {
    std::vector<ClutterItem> items;
    std::vector<Body2> bodies;   // 和 items 一一对应：原位（静止、睡着）
    std::vector<ClutterStall> stalls;
    std::array<int, kClutterGroups> groupCount{};  // 每种组放下了几组
    int groupsTried = 0;         // 抽出来的组数（含因避让被丢掉的）
};

// 摆杂物。spots：要避开的点（delivery 当前这一单的起点和目的地，D067）；spawn：出生点。
// road 可以为 nullptr（没有路面事件时不避减速带、坑洼）。用 stream 59 抽随机数，城市、路面、灯、车都不受影响。
// 每一组要用的随机数先全部抽完，再检查避让：一组被丢掉不会改变别的组的随机数（D066）
ClutterLayout generateClutter(const CityLayout& city, const RoadSurface* road, const ClutterParams& p, std::uint64_t seed,
                              const std::vector<glm::dvec2>& spots, const glm::dvec2& spawn);

// 杂物世界：每个物理步一次 step（在车流之后、玩家之前，D066 计划 §2）
class ClutterWorld {
public:
    void build(ClutterLayout layout, const ClutterParams& p, const glm::dvec2& mapMin, const glm::dvec2& mapMax);
    void clear();
    // 所有杂物回到原位、停下（R 重开、Enter 下一单，默认假设 8）
    void reset();
    // ① 醒着的杂物按摩擦走一步 ② 杂物 ↔ 汽车（汽车推杂物）③ 杂物 ↔ 杂物 ④ 杂物 ↔ 楼、墙、灯杆、路边摊
    void step(double dt, const std::vector<Aabb2>& statics, const std::vector<MovingObb>* cars);

    // 给 Vehicle::step 的（可写）：玩家撞杂物时直接改这里的速度和位置
    DynBodies* dyn() { return m_dyn.bodies.empty() ? nullptr : &m_dyn; }
    // layout().bodies 是原位；现在的状态在 bodies()
    const ClutterLayout& layout() const { return m_layout; }
    const std::vector<Body2>& bodies() const { return m_dyn.bodies; }
    const std::vector<glm::dvec2>& prevPos() const { return m_prevPos; }
    const std::vector<double>& prevYaw() const { return m_prevYaw; }
    std::vector<Aabb2> stallColliders() const;

    int awakeCount() const;
    int movedCount(double thresholdM = 0.5) const;  // 离开原位超过阈值的件数
    double maxPen() const { return m_maxPen; }      // 上一步结束时杂物嵌进楼、墙、灯杆、摊子的最大深度 m
    std::uint64_t hash() const;                     // 全体杂物位置和朝向的哈希（确定性检查）

private:
    void buildGrid();
    template <class F>
    void forNear(const glm::dvec2& p, double r, F&& f) const;

    ClutterLayout m_layout;
    ClutterParams m_p;
    DynBodies m_dyn;
    std::vector<glm::dvec2> m_prevPos;
    std::vector<double> m_prevYaw;
    std::vector<char> m_active;  // 这一步参与碰撞的（开始时醒着，或这一步被撞醒）
    double m_maxPen = 0.0;
    // 均匀网格粗筛（按编号顺序放进格子，遍历顺序固定）。
    // 网格只由位置决定：上次重建以后没有杂物动过，就不用重建（全城约 1.2 万个格子，全睡着时省下每步一次清零 + 前缀和）
    glm::dvec2 m_gridMin{0.0};
    double m_cell = 4.0;
    int m_nx = 1, m_nz = 1;
    std::vector<int> m_cellStart, m_cellItems, m_cellFill;
    bool m_gridValid = false;  // 上一步结束时，网格还和所有杂物的位置一致
};

}  // namespace ride
