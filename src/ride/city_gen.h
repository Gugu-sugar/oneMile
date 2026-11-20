#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

namespace ride {

// 城市生成器（T010）：输入参数和种子，输出一份纯数据的城市布局。不碰 GL，可以单元测试。
//
// 数据按几何维度分四类（D043），记录「城市里有什么」，不记录「怎么画」：
//   点 CityPoint  ：路口、出生点           → 红绿灯、骑手群、导航
//   线 CityRoad   ：道路中线 + 宽度 + 等级  → 车道、沿路缘摆杂物、寻路
//   面 CityArea   ：路口方块、路段、人行道、街区地面、地块 → 杂物摆放区、目的地光圈、绘制
//   体 CityVolume ：楼房 = 底面多边形 + 高度 → 碰撞、绘制
// 碰撞、导航、绘制都读这一份；绘制时由渲染层把它们换算成实例矩阵。
//
// 坐标：世界 XZ 平面（Y 向上），二维点 glm::dvec2 存的是 (x, z)。多边形现在都是矩形，
// 但存成逆时针（俯视，从 +Y 往下看）的顶点列表，以后做 L 形楼只改生成器。
//
// 布局（tech-spec §5「城市生成」）：
//   横竖各 kLines = 7 条道路线，编号 0、3、6 是大路（外圈 + 中间一横一竖），其余是小路。
//   线的坐标按路宽依次累加：线 i 的中心 = 线 i−1 的中心 + 半个路宽 + 街区边长 + 半个路宽。
//   相邻两条线之间是一个街区（6 × 6 个）。街区先退出一圈人行道，再随机切成 2–3 × 2–3 个地块，
//   每块四边各缩进 1–3 m 后放一栋楼，约 10% 的地块空着（留给以后的杂物）。
//   最后整座城平移，让出生点（中间竖向大路、右侧车道、两个路口之间）落在世界原点。

constexpr int kLines = 7;              // 每个方向的道路线数
constexpr int kBlocks = kLines - 1;    // 每个方向的街区数

enum class RoadClass : std::uint8_t { Major, Minor };

struct CityParams {
    double blockM = 62.0;      // 街区边长（两条路的路缘之间，含人行道）m
    double majorW = 14.0;      // 大路车行道宽 m
    double minorW = 8.0;       // 小路车行道宽 m（T010 时 6 m，D045 加宽）
    double sidewalkM = 3.0;    // 人行道宽 m（在街区里面，沿路缘一圈）
    double heightMin = 6.0;    // 楼高下限 m
    double heightMax = 40.0;   // 楼高上限 m
    double emptyLot = 0.1;     // 地块空着的概率
    double setbackMin = 1.0;   // 楼房离地块边的最小缩进 m
    double setbackMax = 3.0;   // 最大缩进 m
    double cornerClear = 4.0;  // 街区转角地块临街两边额外的缩进 m（D045，给路口留拐弯空间）
    std::array<glm::vec3, 6> palette{{{0.93f, 0.55f, 0.45f},
                                      {0.98f, 0.82f, 0.45f},
                                      {0.55f, 0.78f, 0.70f},
                                      {0.55f, 0.68f, 0.90f},
                                      {0.90f, 0.88f, 0.82f},
                                      {0.78f, 0.62f, 0.85f}}};
    bool operator==(const CityParams&) const = default;
};

struct CityPoint {
    enum class Kind : std::uint8_t { Intersection, Spawn };
    Kind kind = Kind::Intersection;
    glm::dvec2 pos{0.0};
    int gi = -1, gj = -1;    // 路口在网格里的编号：竖线 gi（x 方向）、横线 gj（z 方向）；出生点为 -1
    std::vector<int> roads;  // 连着哪几条路（CityLayout::roads 的下标）
};

struct CityRoad {
    glm::dvec2 a{0.0}, b{0.0};  // 中线两端 = 两个路口的中心
    int from = -1, to = -1;     // 两端路口（CityLayout::points 的下标）
    double width = 0;           // 车行道宽 m
    RoadClass cls = RoadClass::Minor;
    bool vertical = false;      // 沿 z 方向（竖线上的路段）
};

struct CityArea {
    enum class Kind : std::uint8_t {
        Junction,      // 路口方块（两条路相交的那块路面）
        RoadSegment,   // 两个路口之间的路面
        Sidewalk,      // 人行道（街区外圈的 4 条）
        BlockGround,   // 街区内部地面（人行道以内）
        Lot,           // 地块（有楼）
        LotEmpty,      // 空地块
    };
    Kind kind = Kind::BlockGround;
    std::vector<glm::dvec2> poly;     // 逆时针顶点（俯视）
    RoadClass cls = RoadClass::Minor; // 只对 Junction（取相交两路里较大的一级）和 RoadSegment 有意义
};

struct CityVolume {
    std::vector<glm::dvec2> footprint;  // 底面多边形，逆时针
    double height = 0;                  // m，从地面 y = 0 算起
    glm::vec3 color{1.0f};
    int block = -1;                     // 所在街区编号 bi + bj·kBlocks
};

struct CityLayout {
    std::uint64_t seed = 0;
    CityParams params;
    std::vector<CityPoint> points;
    std::vector<CityRoad> roads;
    std::vector<CityArea> areas;
    std::vector<CityVolume> volumes;
    std::array<double, kLines> lineX{};  // 竖线中心的 x（已平移）
    std::array<double, kLines> lineZ{};  // 横线中心的 z
    glm::dvec2 mapMin{0.0}, mapMax{0.0}; // 整张地图（含外圈大路）的包围盒
    glm::dvec2 spawn{0.0};               // 出生点 = 原点
    double spawnHeading = 0.0;           // 车头朝 -Z

    // 布局的哈希（FNV-1a，覆盖所有点线面体的数值）：同种子必相同，测试用
    std::uint64_t hash() const;
};

RoadClass lineClass(int line);
double lineWidth(const CityParams& p, int line);
CityLayout generateCity(const CityParams& params, std::uint64_t seed);

// 二维轴对齐包围盒（多边形 → 最小矩形），渲染层和测试都要用
struct Rect2 {
    glm::dvec2 min{0.0}, max{0.0};
    glm::dvec2 center() const { return (min + max) * 0.5; }
    glm::dvec2 size() const { return max - min; }
};
Rect2 boundsOf(const std::vector<glm::dvec2>& poly);
std::vector<glm::dvec2> rectPoly(const glm::dvec2& min, const glm::dvec2& max);

}  // namespace ride
