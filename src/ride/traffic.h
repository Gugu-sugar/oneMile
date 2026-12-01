#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "ride/city_gen.h"
#include "ride/collision.h"

namespace ride {

// 红绿灯（T015，D058）：纯数据 + 纯计算，不碰 GL，可以单元测试。
//
// 哪些路口有灯（D058，Q36 选 A）：
//   大路 × 大路：一定有（地图四角的 L 形弯除外，那里没有要让的横向车）
//   大路 × 小路：按概率 lightProb 随机有
//   小路 × 小路：没有
// 每个有灯的路口分两个方向：沿 x 走的车（LightAxis::X）和沿 z 走的车（LightAxis::Z），两个方向互斥。
//
// 相位（固定周期，design「交通规则」）：每个方向 绿 G → 黄 Y → 红，红灯 = 横向的绿 + 黄。
//   周期 C = 2(G + Y)；路口 k 有一个相位偏移 φ_k ∈ [0, 1)（种子决定，各路口不同步）。
//   局部时间 τ = (t + φ_k·C) mod C
//   X 方向：τ ∈ [0, G) 绿，[G, G + Y) 黄，[G + Y, C) 红
//   Z 方向：整体晚 G + Y：τ' = (τ − (G + Y)) mod C，再按上面同样划分
//   所以任何时刻两个方向里至多一个是绿或黄。t 是场景的物理时间（物理步数 × dt），回放可复现。
//
// 坐标：世界 XZ，二维点 glm::dvec2 存 (x, z)。右侧通行：车头方向 n 的右手边 r = (−n.z, n.x)
// （n = (0, −1) 即车头朝 −Z 时，右手边是 +X，和 vehicle 的约定一致）。

enum class LightColor : int { Green = 0, Yellow = 1, Red = 2 };
enum class LightAxis : int { X = 0, Z = 1 };  // 车沿 x 方向走 / 沿 z 方向走

struct TrafficParams {
    bool enabled = true;       // city.traffic_lights：false 时一盏灯都没有（回归用）
    double green = 20.0;       // 绿灯 s（design）
    double yellow = 3.0;       // 黄灯 s（design）；红灯 = 横向的绿 + 黄
    double lightProb = 0.4;    // 大路 × 小路的路口有灯的概率（D058）
    double stopLineM = 1.5;    // 停止线中心离路口方块边多远 m
    double stopLineW = 0.3;    // 停止线宽（沿行车方向）m
    double poleInset = 0.6;    // 灯杆中心离两条路缘各多远 m（往人行道里缩）
    double poleSize = 0.3;     // 灯杆截面边长 m（碰撞体和画出来的一样大）
    bool operator==(const TrafficParams&) const = default;
};

struct LightPhase {
    LightColor color = LightColor::Green;
    double remain = 0.0;  // 这一色还剩几秒
};

// 周期 C = 2(G + Y)
double cycleLength(const TrafficParams& p);
// 相位偏移 phase（周期的比例）的路口，axis 方向在时刻 t 的灯色
LightPhase phaseAt(const TrafficParams& p, double phase, LightAxis axis, double t);

// 一个来车方向：一条停止线 + 一根灯杆
struct Approach {
    int light = -1;            // 属于哪个路口（TrafficLights::lights() 的下标）
    LightAxis axis = LightAxis::X;
    glm::dvec2 n{0.0};         // 进路口的方向（单位向量，沿行车方向）
    glm::dvec2 stop{0.0};      // 停止线中心线和道路中线的交点
    double halfW = 0.0;        // 这条路车行道的半宽 m（停止线画在右半边；越线判定用整个宽度）
    glm::dvec2 pole{0.0};      // 灯杆中心
    glm::dvec2 head{0.0};      // 灯箱中心的水平位置（来车车道中间的上方）
    glm::dvec2 right() const { return {-n.y, n.x}; }
};

struct TrafficLight {
    int point = -1;             // CityLayout::points 的下标
    int gi = -1, gj = -1;       // 网格编号
    glm::dvec2 center{0.0};     // 路口中心
    double phase = 0.0;         // 相位偏移（周期的比例 0–1）
    std::vector<int> approaches;
};

class TrafficLights {
public:
    // 按城市布局摆灯。用同一种子的独立 PCG32 流（stream 57），城市布局和路面事件都不受影响；
    // 每个路口按固定顺序**总是**取两个随机数（有没有灯、相位），所以改 lightProb 不会打乱各路口的相位
    static TrafficLights build(const CityLayout& city, const TrafficParams& params, std::uint64_t seed);

    const TrafficParams& params() const { return m_params; }
    const std::vector<TrafficLight>& lights() const { return m_lights; }
    const std::vector<Approach>& approaches() const { return m_approaches; }
    bool empty() const { return m_lights.empty(); }

    LightPhase phase(int approach, double t) const;

    // 车前方最近的停止线：车在停止线外侧（还没越线）、横向在车行道宽度 + slack 以内、
    // 车头大致朝路口（fwd·n > 0.3）、距离 ≤ maxDist。没有时 approach = −1
    struct Ahead {
        int approach = -1;
        double dist = 0.0;  // 沿 n 到停止线中心的距离 m
    };
    Ahead ahead(const glm::dvec2& pos, const glm::dvec2& fwd, double maxDist, double slack = 0.5) const;

    // 这一步 p0 → p1 从外侧越过了哪条停止线（只认朝路口里的方向，横向在整个车行道宽度以内）；没有返回 −1
    int crossed(const glm::dvec2& p0, const glm::dvec2& p1) const;

    // 灯杆的碰撞体（和楼房同一套，T011）
    std::vector<Aabb2> poleColliders() const;

private:
    TrafficParams m_params;
    std::vector<TrafficLight> m_lights;
    std::vector<Approach> m_approaches;
};

// 闯红灯计数：每个物理步喂一次车的后轮着地点。越过停止线那一步本方向是红灯 → 记一次（黄灯不算，D058 ⑤）。
// 一步移动超过 kTeleport（R 重开、Enter 下一单是瞬移）不判。
class RedRunDetector {
public:
    static constexpr double kTeleport = 1.0;  // m；最高车速 40 km/h 一步（1/120 s）只走 9 cm
    // 返回这一步闯了哪个来车方向（−1 = 没闯）
    int step(const TrafficLights& lights, const glm::dvec2& p0, const glm::dvec2& p1, double t);
    int count() const { return m_count; }
    int lastEvent() const { return m_last; }
    void reset() { m_count = 0; m_last = -1; }

private:
    int m_count = 0;
    int m_last = -1;
};

}  // namespace ride
