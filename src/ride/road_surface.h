#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "ride/city_gen.h"

namespace ride {

// 路面高度（T012，tech-spec §5「悬挂」）：纯数据 + 纯计算，不碰 GL，可以单元测试。
//
// 路面高度 h(x, z) 由三类东西叠加：
//   台阶 Step  ：矩形顶面（人行道、有楼的地块 0.15 m，空地 0.22 m，和画出来的高度一致，D044）。没有台阶的地方是 0（车行道、路口）。
//               修订 1（D052）：台阶外圈有一段长 bevel 的斜坡（马路牙子的坡道），离矩形 d 远处高 top·(1 − d/bevel)
//   凸起 Bump  ：减速带，沿行车方向是余弦剖面 h = H·½(1 + cos(2πs/W))，|s| ≤ W/2
//   凹陷 Dip   ：坑洼和井盖，都是平底、边沿直上直下（修订 1：坑洼原来是光滑的碗，没有冲击），坑洼更深
// 坐标：世界 XZ，二维点 glm::dvec2 存 (x, z)。

struct RoadBump {
    glm::dvec2 a{0.0}, b{0.0};  // 中线两端（横跨车行道）
    double width = 0.35;        // 沿行车方向的宽 W m
    double height = 0.05;       // 高 H m
    double taper = 0.0;         // 两端横向斜坡长 m（T014）：端头 u 处高度再乘 ½(1 − cos(π·u/taper))；0 = 直上直下（测试跑道）
};

struct RoadDip {
    enum class Kind : std::uint8_t { Pothole, Manhole };
    Kind kind = Kind::Pothole;
    glm::dvec2 center{0.0};
    double radius = 0.35;  // m
    double depth = 0.05;   // 往下多深 m（正数）
};

struct RoadStep {
    Rect2 rect;
    double top = 0.15;  // 顶面高度 m
};

// CSV 里「车轮压着什么」的编号
enum class RoadFeature : int { None = 0, Bump = 1, Pothole = 2, Manhole = 3, Step = 4 };

// 城市里摆放路面事件的参数（都进 tuning：city.*）
struct RoadParams {
    double bumpProb = 0.35;       // 每段路放一条减速带的概率
    double bumpH = 0.055;         // 减速带高 m（修订 1：5 → 6 cm，D052；T014：6 → 5.5 cm，人定，D057）
    double bumpW = 0.35;          // 减速带宽（沿行车方向）m
    double bumpDistMin = 12.0;    // 减速带离路口的距离范围 m
    double bumpDistMax = 20.0;
    double bumpGapMin = 1.2;      // T014：缺口宽度范围 m（每条减速带至少一个，大路每个方向一个，D057）
    double bumpGapMax = 2.0;
    double bumpTaper = 0.3;       // T014：减速带两端的横向斜坡长 m
    int potholeMinorMax = 2;      // 每段小路最多几个坑洼
    int potholeMajorMax = 1;      // 每段大路最多几个坑洼
    double potholeRMin = 0.25;    // 坑洼半径范围 m
    double potholeRMax = 0.5;
    double potholeDepthMin = 0.06;  // 坑洼深度范围 m（修订 1：4–8 → 6–10 cm，同时改成直边，D052）
    double potholeDepthMax = 0.10;
    double manholeProb = 0.5;     // 每段大路放一个井盖的概率
    double manholeR = 0.35;       // 井盖半径 m
    double manholeDepth = 0.015;  // 井盖下沉 m
    double gap = 3.0;             // 路面事件彼此之间、离路口的最小间隔 m
    double curbBevel = 1.0;       // 马路牙子外圈斜坡的水平长度 m（修订 1，D052；人定 1 m，D053；0 = 直上直下）
    double curbTop = 0.15;        // 人行道和有楼的地块的顶面 m（造型尺寸，和 city 场景画的一致，不进 tuning）
    double grassTop = 0.22;       // 空地块的顶面 m
    bool operator==(const RoadParams&) const = default;
};

class RoadSurface {
public:
    void clear();
    void addBump(const RoadBump& b) { m_bumps.push_back(b); }
    void addDip(const RoadDip& d) { m_dips.push_back(d); }
    void addStep(const RoadStep& s) { m_steps.push_back(s); }
    // 台阶外圈斜坡的水平长度 m（0 = 直上直下）。在 finalize 之前设
    void setCurbBevel(double b) { m_bevel = b > 0 ? b : 0.0; }
    double curbBevel() const { return m_bevel; }
    // 加完以后调用一次：建空间索引（8 m 的均匀网格）
    void finalize();

    // 路面高度 h(p)
    double height(const glm::dvec2& p) const;
    // 轮子接触高度：半径 r 的轮子在 p 处、沿 dir 方向（单位向量）滚动时，轮子最低点的高度。
    //   w = max over |s| ≤ r 的 [ h(p + s·dir) − (r − √(r² − s²)) ]
    // 即「前后 ±r 内哪一点先顶到轮子」。平路上 w = h(p)；台阶变成半径 r 的圆弧；比轮子小的坑轮子掉不到底。
    double contactHeight(const glm::dvec2& p, const glm::dvec2& dir, double r) const;
    // 半径 r 的轮子在 p 处压着什么（只给 CSV 和调试看）
    RoadFeature featureAt(const glm::dvec2& p, double r) const;

    const std::vector<RoadBump>& bumps() const { return m_bumps; }
    const std::vector<RoadDip>& dips() const { return m_dips; }
    const std::vector<RoadStep>& steps() const { return m_steps; }

private:
    // 三部分在 p 处的高度，只看 ids 里列出的：减速带（光滑）、台阶（顶面常数 + 外圈斜坡）、坑洼和井盖（常数）
    double bumpPart(const glm::dvec2& p, const std::vector<int>& bumpIds) const;
    double stepPart(const glm::dvec2& p, const std::vector<int>& stepIds) const;
    double dipPart(const glm::dvec2& p, const std::vector<int>& dipIds) const;
    void gather(const glm::dvec2& mn, const glm::dvec2& mx, std::vector<int>& bumps, std::vector<int>& dips,
                std::vector<int>& steps) const;

    std::vector<RoadBump> m_bumps;
    std::vector<RoadDip> m_dips;
    std::vector<RoadStep> m_steps;
    double m_bevel = 0;  // 台阶外圈斜坡长 m

    // 均匀网格：每格记录和它相交的特征下标（编码：类型 × 2^28 + 下标）
    static constexpr double kCell = 8.0;
    glm::dvec2 m_gridMin{0.0};
    int m_nx = 0, m_nz = 0;
    std::vector<std::vector<int>> m_cells;
};

// 城市的路面（T012）：台阶来自城市的「面」；减速带、坑洼、井盖用同一种子的另一条 PCG32 流（stream 55）
// 摆放（T014 起减速带的缺口另用一条流 stream 56，减速带沿路的位置、坑洼、井盖都不受影响），
// 所以楼房和道路的布局不受影响。只放在路段里，离路口和彼此至少 gap。
RoadSurface buildCityRoad(const CityLayout& layout, const RoadParams& params, std::uint64_t seed);

}  // namespace ride
