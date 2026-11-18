#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "box/soup.h"  // BowlShape、SoupParams（两个模型共用同一套参数）

namespace box {

// 汤 v1（T006，tech-spec §4.1）：高度场 + 虚拟管道法浅水方程。算法说明见 docs/algorithms/soup-shallow-water.md。
//
// 和 v0（box::Soup，一整块平面）的区别：汤面是一张 N×N 的「高度图」，每个格子有自己的水深，
// 所以能起波纹、能局部堆高。对外接口与 v0 相同：输入等效重力 g_eff，输出体积和完好度。
//
// 坐标：箱子坐标系（x 右、y 上、z 后），原点在碗内壁最低点，和 v0 一致。
//
// 网格（俯视，N = 8 的示意；· 是碗外的格子，o 是碗内的格子）：
//      · · · · · · · ·        每个格子存：碗底高度 b（抛物面 a·r²）、水深 h。汤面高度 η = b + h。
//      · · o o o o · ·        相邻两格之间有一根「管道」，存一个带符号的流量 q（m²/s，每单位宽度）：
//      · o o o o o o ·          qx[i,j]：格 (i−1,j) → 格 (i,j)，朝 +x 为正
//      · o o o o o o ·          qz[i,j]：格 (i,j−1) → 格 (i,j)，朝 +z 为正
//      · o o o o o o ·        碗内格与碗外格之间的管道是「碗沿」：只许往外流，流出去的就是洒了。
//      · · o o o o · ·
//      · · · · · · · ·
//
// 每个小步做四件事（substep()）：
//   1) 加速：q += dt · h_f · ( g_w·(η_左 − η_右)/Δx + g_x )   —— 高度差产生的压力 + 「倾斜重力」
//   2) 限流：某格要流出的总量超过它现有的水时，把它流出的管道按同一比例缩小（水深不会变负）
//   3) 搬水：h += dt·(流入 − 流出)/Δx                        —— 一格少的就是另一格多的，体积守恒
//   4) 记账：流过碗沿的量累加到「已洒体积」
class SoupSwe {
public:
    // 一次 step() 里从某段碗沿流出去的汤（T008 的湿痕、以后的飞溅粒子用）
    struct SpillEvent {
        glm::dvec2 pos;     // 流出位置（碗沿上，水平面 x、z）
        glm::dvec2 dir;     // 流出方向（单位向量，沿网格轴）
        double volume = 0;  // 本次 step 流出的体积 m³
        double speed = 0;   // 流出时的最大流速 m/s
    };
    // 汤面的最小二乘平面：η ≈ level + slope·(x, z)，以及汤面偏离这个平面的均方根（波纹的大小）
    struct SurfaceFit {
        glm::dvec2 slope{0.0};
        double level = 0;      // 平面在 x = z = 0 处的高度 m
        double rippleRms = 0;  // m
        int wetCells = 0;
    };

    // 建网格并装汤。gridN：每边格数（含四周各 kMargin 格碗外的格子）
    void reset(const BowlShape& bowl, const SoupParams& p, int gridN = 64);
    // 推进 dt。内部先按 240 Hz 切子步，每个子步再按稳定条件（CFL）切成若干小步
    void step(const glm::dvec3& gEff, const SoupParams& p, double dt);

    double volume() const { return m_v0 - m_spilled + m_added; }  // 当前体积 m³（结构上只因溢出而减少）
    double initialVolume() const { return m_v0; }
    double fraction() const { return m_v0 > 0 ? volume() / m_v0 : 0.0; }
    double spilledVolume() const { return m_spilled; }
    double gridVolume() const;  // Σh·Δx²：直接数格子里的水（测试用，应与 volume() 相等）

    // ---- 网格数据（渲染、测试用） ----
    int n() const { return m_n; }
    double cellSize() const { return m_dx; }
    const BowlShape& bowl() const { return m_bowl; }
    bool inside(int i, int j) const { return m_inside[idx(i, j)] != 0; }
    double bed(int i, int j) const { return m_b[idx(i, j)]; }
    double depth(int i, int j) const { return m_h[idx(i, j)]; }
    const std::vector<double>& depths() const { return m_h; }
    glm::dvec2 cellCenter(int i, int j) const {
        return {(i + 0.5 - 0.5 * m_n) * m_dx, (j + 0.5 - 0.5 * m_n) * m_dx};
    }

    // ---- 给别的系统用的查询（T007 薯条泡汤、T008 预警和湿痕、以后的粒子） ----
    double surfaceAt(const glm::dvec2& xz) const;      // 汤面高度（所在格子的 η；碗外返回碗沿高度）
    glm::dvec2 velocityAt(const glm::dvec2& xz) const;  // 水平流速 m/s（所在格子四根管道的平均 ÷ 水深）
    // 在某处加水（v > 0）或取水（v < 0，最多取光那一格）。返回实际加减的体积。碗外返回 0
    double addVolume(const glm::dvec2& xz, double v);
    SurfaceFit fitPlane() const;
    // 碗沿高度 − 汤面最高点（m）。≤ 0 表示已经漫过碗沿。
    // minDepth：水深不到它的格子不算汤面。汤退下去后碗壁上会挂一层薄膜，预警（T008）要把它排除
    double rimGap(double minDepth = kWetDepth) const;
    const std::vector<SpillEvent>& spillEvents() const { return m_events; }  // 最近一次 step() 的溢出
    int lastSubsteps() const { return m_lastSub; }  // 最近一个 240 Hz 子步内部切了几小步

    static constexpr double kMaxSubDt = 1.0 / 240.0;  // 箱内子步（tech-spec §3）
    static constexpr int kMargin = 2;                 // 碗口外接正方形四周多留的格数
    static constexpr double kWetDepth = 1e-4;         // 水深超过 0.1 mm 才算「有汤」（统计和查询用，不影响模拟）

private:
    struct Face {      // 碗内两格之间的管道
        int q, a, b;   // 流量数组下标；a → b 为正
    };
    struct RimFace {   // 碗沿：碗内格 cell 与碗外格之间的管道
        int q, cell;
        int axis;      // 0 = x 方向（qx），1 = z 方向（qz）
        double sign;   // 往外流时 q 的符号（+1：碗外在正方向一侧）
        glm::dvec2 pos;
    };
    int idx(int i, int j) const { return j * m_n + i; }
    int cellAt(const glm::dvec2& xz) const;  // 所在格子的下标，出界返回 -1
    void substep(double gx, double gz, double gw, double gMag, const SoupParams& p, double dt, double decay);

    BowlShape m_bowl;
    int m_n = 0;
    double m_dx = 0;
    std::vector<double> m_b, m_h;     // 碗底高度、水深（N×N）
    std::vector<uint8_t> m_inside;    // 1 = 碗内
    std::vector<double> m_qx, m_qz;   // 管道流量：qx (N+1)×N，qz N×(N+1)
    std::vector<double> m_tmp;        // 平滑流量时的临时拷贝
    std::vector<double> m_k;          // 限流系数（每格）
    std::vector<int> m_cells;         // 碗内格子的下标
    std::vector<Face> m_fx, m_fz;     // 碗内的管道
    std::vector<RimFace> m_rim;       // 碗沿的管道
    std::vector<double> m_rimVol, m_rimSpeed;  // 本次 step 各段碗沿的流出体积、最大流速
    std::vector<double> m_rimHead;             // 当前小步各段碗沿的水头 H（汤面高出碗沿多少）
    std::vector<SpillEvent> m_events;
    double m_v0 = 0, m_spilled = 0, m_added = 0;
    int m_lastSub = 0;
};

}  // namespace box
