#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "box/soup_swe.h"

namespace box {

// 湿痕和溢出预警的纯逻辑（T008，tech-spec §4.3、§4.4）。这个文件没有 GL 调用，可以单元测试。
// 算法说明见 docs/algorithms/stain.md。
//
// 数据流：
//   SoupSwe 的溢出事件 → Stain::deposit() 算落点 → ① 累积到 CPU 上的 64² 统计网格（CSV、测试用）
//                                                   ② 排进待画队列 → StainGL 在渲染时画进 512² 纹理
// 为什么要两份：CSV 必须与帧率无关，而 GPU 纹理是渲染时才更新的，不能拿来出统计量。

struct StainParams {
    double sigma = 0.009;  // 斑点的高斯半径 σ（m）
    double stretch = 1.5;  // 沿落地速度方向拉长：σ_沿 = σ·(1 + stretch·|v|)，单位 s/m
};

// 一块待画的高斯斑点（箱子坐标系的水平面 x、z）
struct StainSplat {
    glm::vec2 pos{0.0f};
    glm::vec2 dir{1.0f, 0.0f};  // 拉长的方向（单位向量）
    float sigmaAlong = 0.0f, sigmaAcross = 0.0f;  // m
    float volume = 0.0f;                          // m³
};

class Stain {
public:
    struct Landing {
        glm::dvec2 pos{0.0};  // 落点
        glm::dvec2 vel{0.0};  // 落地时的水平速度
    };

    // halfWidth：箱底半宽；keepOut：碗外壁半径（落点不会落进碗脚里）；fallHeight：碗沿到箱底的高度
    void reset(double halfWidth, double keepOut, double fallHeight);
    // 溢出事件按解析平抛直接算落点（T008）。等于 landing() + depositAt()
    void deposit(const SoupSwe::SpillEvent& e, const glm::dvec3& gEff, const StainParams& p);
    // 已知落点和落地时的水平速度，画一块斑点（T022：液滴落地时调用；斑点的大小、拉长公式和 T008 相同）
    void depositAt(const glm::dvec2& pos, const glm::dvec2& vel, double volume, const StainParams& p);
    // T026：从快照还原。纹理是在显卡上一块块累加出来的，没法拷：代数加一让渲染端清空纹理，再把快照之前画过的斑点全部重新排队
    void restoreFrom(const Stain& snap);

    // 从碗沿平抛到箱底的落点。纯函数。
    static Landing landing(const glm::dvec2& rimPos, double speed, const glm::dvec3& gEff, double fallHeight,
                           double halfWidth, double keepOut);

    // ---- 统计量：全部只增不减（reset 除外） ----
    double volume() const { return m_volume; }      // 落到箱底的总体积 m³
    double wetArea() const { return m_wetCells * m_cellSize * m_cellSize; }  // 湿的面积 m²
    double peak() const { return m_peak; }          // 最厚处的液膜厚度 m
    glm::dvec2 centroid() const { return m_volume > 0.0 ? m_moment / m_volume : glm::dvec2(0.0); }  // 体积加权重心

    // ---- 给渲染用 ----
    const std::vector<StainSplat>& pending() const { return m_pending; }
    void clearPending();
    // T025：这一步新画的斑点（箱底液膜的流动从这里取，每步取完清空）
    const std::vector<StainSplat>& recent() const { return m_recent; }
    void clearRecent() { m_recent.clear(); }
    unsigned generation() const { return m_generation; }  // 每次 reset 加一：渲染端据此清空纹理
    double halfWidth() const { return m_halfWidth; }
    double keepOut() const { return m_keepOut; }
    double fallHeight() const { return m_fallHeight; }

    // 统计网格（测试用）：Σ 格子厚度 × 格子面积，应约等于落在箱底范围内的体积
    double gridVolume() const;

    static constexpr int kGrid = 64;              // 统计网格每边的格数
    static constexpr double kWetFilm = 5e-5;      // 液膜厚度超过 0.05 mm 才算「湿」（只影响统计）
    static constexpr double kMergeSize = 0.004;   // 待画队列按 4 mm 的格子合并

private:
    void addToGrid(const StainSplat& s);
    void enqueue(const StainSplat& s);

    double m_halfWidth = 0.2, m_keepOut = 0.0, m_fallHeight = 0.06;
    double m_cellSize = 0.0;
    std::vector<double> m_cells;  // 每格的液膜厚度 m
    int m_wetCells = 0;
    double m_volume = 0.0, m_peak = 0.0;
    glm::dvec2 m_moment{0.0};  // Σ 体积 × 落点
    unsigned m_generation = 0;

    // 渲染可能比物理慢得多：同一个小格子里的斑点合并成一块，队列长度就有上限
    std::vector<StainSplat> m_pending;
    std::vector<StainSplat> m_recent;  // T025：本步新斑点（不合并）
    std::vector<StainSplat> m_history;  // T026：reset 以来画过的全部斑点（不合并；快照还原时重画）
    std::vector<int> m_binToPending;  // 合并格 → m_pending 的下标（-1 表示空）
    std::vector<int> m_usedBins;
    int m_bins = 0;
};

struct SpillWarningParams {
    double gapOn = 0.012;      // 液面离碗沿小于它就报警 m
    double gapRelease = 0.003;  // 迟滞：要回到 gapOn + 它以上才解除 m
    double hold = 0.4;         // 报警至少持续这么久 s
    double fadeIn = 0.04;      // 边框变红的时间常数 s
    double fadeOut = 0.2;      // 边框褪色的时间常数 s
};

// 溢出预警状态机。迟滞 + 最短持续时间：液面在阈值附近来回晃时，边框不会闪个不停。
class SpillWarning {
public:
    void reset();
    void update(double gap, const SpillWarningParams& p, double dt);
    bool active() const { return m_active; }
    double level() const { return m_level; }  // 边框强度 0..1（渐入渐出）
    double levelPrev() const { return m_levelPrev; }

private:
    bool m_active = false;
    double m_heldFor = 0.0, m_level = 0.0, m_levelPrev = 0.0;
};

}  // namespace box
