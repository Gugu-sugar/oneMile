#pragma once
#include <vector>

#include <glm/glm.hpp>

namespace box {

// T026 有盖的液体（可乐杯、塑料盒里的酸辣粉）：盖着看不见液面，只关心「开口处液面有多高、漏出去多少」。
// 原理见 docs/algorithms/sealed-liquid.md。纯 CPU、不依赖 GL，可以单元测试。
//
// 模型（和 T005 汤 v0 同一个思路，D097 a）：
//   · 容器当竖直圆柱（半径 R，从内底量起）；液面是一个会摆的平面 η(x, z) = h̄ + mₓ·x + m_z·z（以容器轴为原点）。
//     h̄ = V / (πR²) 是平均液深；倾斜的平面绕轴心转，体积不变（圆柱里 ∫(mₓx + m_z z)dA = 0）。
//   · 静止时液面垂直于等效重力 g（箱子坐标系）：m_eq = (gₓ, g_z) / |g_y|（g 往 +x 推，液体堆向 +x，mₓ > 0）。
//   · 液面不会立刻跟上，而是绕平衡位置做阻尼振荡（圆柱里第一阶晃动模态，Ibrahim《Liquid Sloshing Dynamics》）：
//         m̈ = −ω²·(m − m_eq) − 2ζω·ṁ，   ω² = |g|·k·tanh(k·h̄)，k = 1.841 / R
//     1.841 是一阶贝塞尔函数导数 J₁′ 的第一个零点；圆柱里这个频率是精确的（碗里的汤 v0 拿它当近似）。
//   · 漏：开口处液面高过盖子 Δh = η(开口) − 盖高 > 0 时，按小孔出流（Torricelli）
//         Q = C_d · A · √(2·|g|·Δh)
//     A 是开口的有效面积，C_d ≈ 0.6 是流量系数。漏出的体积从 V 里扣（体积守恒：剩下的 + 漏掉的 = 开始的）。
//   · 开口两种：吸管孔（盖上一个固定的点，离轴心 holeR，方向 holeDir）；盖缝（盖子边一整圈，取 r = R 上液面最高的那一点）。
struct SealedLiquidParams {
    double radius = 0.036;      // 容器内半径 R m（杯子是上宽下窄的锥台，取平均）
    double lidY = 0.12;         // 盖子下表面离内底多高 m（液面过了它才会漏）
    double fill = 0.85;         // 开局液深 = lidY × fill
    bool rimGap = false;        // true：开口是盖子边的一圈缝；false：盖上的一个孔
    glm::dvec2 hole{0.015, 0};  // 孔的位置（相对容器轴，箱子坐标的 x、z）m（rimGap 时不用）
    double holeArea = 8e-6;     // 开口的有效面积 m²
    double crackHead = 0.0;     // T026 修订：盖子卡扣密封门槛 m（Δh 超过它才顶开盖缝渗漏，0 = 无门槛）
    double cd = 0.6;            // 流量系数 C_d
    double damping = 0.08;      // 晃动阻尼比 ζ
};

class SealedLiquid {
public:
    struct Leak {
        glm::dvec2 at{0.0};  // 从哪里漏出来（相对容器轴，x、z）m：孔的位置或盖缝上液面最高的那一点
        double volume = 0;   // 这一步漏了多少 m³
        double speed = 0;    // 出流速度 √(2·|g|·Δh_eff) m/s（供飞溅液滴从盖缝射出用）
    };

    void reset(const SealedLiquidParams& p);
    // 推进 dt（内部按 240 Hz 切子步）。gEff：箱子坐标系的等效重力 m/s²
    void step(const glm::dvec3& gEff, const SealedLiquidParams& p, double dt);

    double volume() const { return m_v; }
    double initialVolume() const { return m_v0; }
    double fraction() const { return m_v0 > 0 ? m_v / m_v0 : 0.0; }
    double leaked() const { return m_leaked; }  // 累计漏出 m³
    double meanDepth() const { return m_h; }
    glm::dvec2 slope() const { return m_m; }
    // 液面在 (x, z) 处的高度（离内底）m
    double surfaceAt(const glm::dvec2& xz) const { return m_h + glm::dot(m_m, xz); }
    // 开口处液面离盖子还差多少 m（负数 = 已经顶到盖子）
    double gapAtOpening(const SealedLiquidParams& p) const;
    const std::vector<Leak>& leaks() const { return m_leaks; }  // 本次 step 漏出的（按子步合并成一条）

    static double omega(double gMag, double meanDepth, double radius);  // 一阶晃动角频率 rad/s
    static constexpr double kSubDt = 1.0 / 240.0;

private:
    glm::dvec2 openingPoint(const SealedLiquidParams& p) const;
    double m_v0 = 0, m_v = 0, m_h = 0, m_leaked = 0;
    glm::dvec2 m_m{0.0}, m_mRate{0.0};
    std::vector<Leak> m_leaks;
};

}  // namespace box
