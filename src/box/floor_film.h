#pragma once
#include <cstdint>
#include <functional>
#include <vector>

#include <glm/glm.hpp>

#include "box/stain.h"

namespace box {

// 箱底液膜的流动（T025 B，tech-spec §4.3c）。纯逻辑、没有 GL，可以单元测试。算法说明见 docs/algorithms/stain.md §7。
//
// 箱底铺一张 N×N 的高度场（默认 128，约 3 mm 一格），和碗里的汤同一套「虚拟管道」浅水方程：
//   每格存：水深 h、地面高度 b（箱底的起伏）、挡没挡住（碗脚、容器底面）、湿没湿过
//   每两格之间存：流速 u（m/s），ux 朝 +x、uz 朝 +z 为正；流量 q = u·h_f（h_f：上游格能流的水深）
// 每个小步：
//   1) 加速   u += dt·( g_n·(η_A − η_B)/Δx + g_t )           η = b + h；g_n 是等效重力的竖直分量，g_t 是水平分量
//   2) 摩擦   u ← u / (1 + 3ν·dt / h_e²)                     层流薄膜的底摩擦（隐式欧拉，h 很薄时也稳）；
//             h_e = min(h_f, layerMax)：厚积水来回晃时，速度剖面来不及长满整个水深，只在贴底一层里变化（边界层）
//   3) 门槛   接触角滞后：一格只有超过 h_pin 的部分能流走（后退时留下薄膜）；
//             往没湿过的格子前进，要源格水深 ≥ h_adv（前沿要攒到一定厚度才往前爬）
//   4) 限流   一格要流出的总量超过它能流的部分时，按比例缩小它流出的管道
//   5) 搬水   h += dt·(流入 − 流出)/Δx                        体积严格守恒
//
// 坐标：箱子坐标系的水平面 x、z；格 (i, j) 的中心在 ((i + ½)Δx − 半宽, (j + ½)Δx − 半宽)。
struct FloorFilmParams {
    double nu = 2e-6;          // 运动粘度 m²/s（水约 1e-6；清汤约 1.5–3 mPa·s ÷ 密度）
    double hPin = 1.0e-4;      // 后退门槛 m：流过的地方至少留下这么厚
    double hAdv = 2.0e-3;      // 前进门槛 m：往干的地方爬，前沿要有这么厚（一摊汤停下时平均约一半厚）
    double layerMax = 1.5e-3;  // 摩擦按的最大厚度 m：积水再厚，晃动时只有贴底这么厚的一层被拖住（非定常流的边界层）
    int maxSubsteps = 12;      // 一个物理步最多分几个小步（按 CFL 自动选）
    double cfl = 0.7;          // 每个小步里波和流动最多走过几分之一格
};

// 箱底起伏（人 12/9：实际箱底凹凸不平）：周期分形噪声，去均值后按 RMS 缩放；另加一个中间下凹的抛物面
struct FloorReliefParams {
    double rms = 5e-4;         // 起伏的均方根 m（0 = 平地）
    double scale = 0.05;       // 起伏的尺度 m（噪声一格多大）
    double sag = 0.0;          // 中间比四角低多少 m（0 = 不下凹）
    uint32_t seed = 25;        // 噪声种子（固定：每次开局一样）
    // 表面不均匀：每格的前进门槛 = h_adv × (1 + pinVar·z)，z 是均值 0、标准差 1 的噪声（尺度 pinScale）。
    // 真实表面上接触线被一处处小瑕疵卡住，边缘弯弯曲曲；门槛处处一样时前沿只会沿网格轴方向一格一格推，边缘是方的
    double pinVar = 0.5;
    double pinScale = 0.01;    // m
    bool operator==(const FloorReliefParams&) const = default;
};

class FloorFilm {
public:
    // solid(x, z)：这个水平位置是不是被挡住了（碗脚、容器底面）。只在 reset 时调用
    void reset(int n, double halfWidth, const FloorReliefParams& relief, const std::function<bool(double, double)>& solid);
    // 一块高斯斑点（和 Stain 同一个公式，含沿速度拉长），只铺在没被挡住的格子上并归一化：体积严格守恒
    void addSplat(const StainSplat& s);
    // 推进 dt。gEff：箱子坐标系里的等效重力
    void step(const glm::dvec3& gEff, double dt, const FloorFilmParams& p);
    // T026：拿走容器以后换挡住的格子，水不清空（新挡住的格子里如果有水，体积挪不走，直接清掉——只会拿走容器，不会新放）
    void setSolid(const std::function<bool(double, double)>& solid);
    // T026：从快照还原。版本号继续往上加（不用快照里的旧号），渲染端一定会重新上传
    void restoreFrom(const FloorFilm& snap);

    // ---- 统计量 ----
    double volume() const;           // 总体积 m³（等于加进来的总量）
    double mobileVolume(const FloorFilmParams& p) const;  // 超过 h_pin、还能流的体积 m³
    double wetArea() const { return m_wetCount * m_dx * m_dx; }  // 湿过的面积 m²（只增不减）
    double peak() const;             // 现在最厚处 m
    glm::dvec2 centroid() const;     // 体积加权重心
    double meanSpeed() const { return m_meanSpeed; }  // 上一步结束时按体积加权的平均流速 m/s
    int lastSubsteps() const { return m_lastSub; }
    double maxSpeed() const { return m_maxU; }  // 上一步里真有水在流的管道的最大流速 m/s（决定下一步分几个小步）

    // ---- 给渲染和测试 ----
    int size() const { return m_n; }
    double cellSize() const { return m_dx; }
    double halfWidth() const { return m_hw; }
    const std::vector<double>& depth() const { return m_h; }      // m_h[j·N + i]
    const std::vector<double>& ground() const { return m_b; }
    const std::vector<double>& speedX() const { return m_ux; }  // 测试用：x 方向管道的流速，下标 j·(N+1) + i
    const std::vector<double>& speedZ() const { return m_uz; }  // 下标 j·N + i
    const std::vector<uint8_t>& solidMask() const { return m_solid; }
    const std::vector<uint8_t>& wetMask() const { return m_wet; }
    unsigned version() const { return m_version; }  // 液膜变了就加一（渲染端据此决定要不要重新上传）
    bool empty() const { return m_n == 0; }

    // 测试用：直接设某格的水深（会标成湿过）
    void setDepth(int i, int j, double h);

private:
    size_t idx(int i, int j) const { return static_cast<size_t>(j) * m_n + i; }
    void substep(const glm::dvec3& g, double dt, const FloorFilmParams& p);
    void markWet(int i, int j);  // 水深够了就标成湿过；有水的格子并进包围盒

    int m_n = 0;
    double m_hw = 0.2, m_dx = 0.0;
    std::vector<double> m_h, m_b;
    std::vector<uint8_t> m_solid, m_wet;
    std::vector<double> m_advK;        // 每格前进门槛的倍数（表面不均匀，见 FloorReliefParams::pinVar）
    std::vector<double> m_ux, m_uz;    // 管道里的流速 m/s：ux[j·(N+1) + i] 是格 (i−1, j) → (i, j)；uz[j·N + i] 是格 (i, j−1) → (i, j)
    std::vector<double> m_qx, m_qz;    // 这一小步的流量 m²/s（= u·h_f，再限流），下标同上
    std::vector<double> m_out;         // 每格这一小步要流出的总量（限流用）
    int m_wetCount = 0;
    double m_meanSpeed = 0.0;
    int m_lastSub = 0;
    unsigned m_version = 0;
    bool m_moving = false;             // 上一小步还有流量（渲染端据此决定要不要重新上传）
    double m_maxU = 0.0;               // 上一步的最大流速 m/s（估计下一步分几个小步）
    int m_i0 = 0, m_i1 = -1, m_j0 = 0, m_j1 = -1;  // 有水的格子的包围盒（只会变大）：只在它外扩一圈的范围里算
};

}  // namespace box
