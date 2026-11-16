#pragma once
#include <glm/glm.hpp>

namespace box {

// 汤 v0（T005，tech-spec §4.1）：汤面是一个平面，像阻尼弹簧一样追随「垂直于等效重力」的方向；
// 越过碗沿的部分倒掉。W2 换成浅水方程，接口（体积、洒出量）保持不变。
//
// 坐标：箱子坐标系（x 右、y 上、z 后），原点放在**碗内壁最低点**（渲染时再平移到碗的位置）。
// 碗内壁：抛物面 y = a·r²，a = D/R²（R 碗口内半径，D 碗内深）。
// 汤面：平面 y = mₓ·x + m_z·z + c。斜率 m = (mₓ, m_z)。
//
// 关键几何事实（推导见 docs/algorithms/soup-v0.md）：
//   抛物面与平面之间的体积 V = π·d²/(2a)，其中 d = c + |m|²/(4a)。
//   → 体积只取决于 d，与倾斜无关；交线投影到水平面是圆：圆心 m/(2a)，半径 ρ = √(d/a)。
struct SoupParams {
    double fill = 0.45;        // 初始汤深 / 碗深（0..1）
    double freqScale = 1.0;    // 晃动频率 = 一阶模态频率 × 这个系数
    double damping = 0.08;     // 阻尼比 ζ（0 = 永远晃，1 = 临界阻尼不回摆）
    double spillCoeff = 0.57;  // 溢出流量系数 C：Q = C·b·√|g|·H^{3/2}（宽顶堰 ≈ 0.6·(2/3)·√2 ≈ 0.57）
    double viscosity = 2e-6;   // 运动黏度 ν（m²/s，水 ≈ 1e-6）。只有 v1（SoupSwe）用：薄水层的贴壁摩擦
    double smoothing = 2e-5;   // 流量平滑系数（m²/s）。只有 v1 用：抹掉一两格大小的锯齿，不影响整碗的晃动
};

struct BowlShape {
    double radius = 0.08;  // R：碗口内半径 m
    double depth = 0.055;  // D：碗内深 m
    double a() const { return depth / (radius * radius); }
    double fullVolume() const;  // 装满到碗沿的体积 m³ = π·D·R²/2
};

class Soup {
public:
    struct State {
        glm::dvec2 slope{0.0};     // 汤面斜率 (mₓ, m_z)：mₓ > 0 表示右边高
        glm::dvec2 slopeRate{0.0};
        double d = 0;              // 体积参数 d（m），V = π d²/(2a)
    };

    void reset(const BowlShape& bowl, const SoupParams& p);
    // 推进 dt（内部再按 maxSubDt 细分），gEff 是箱子坐标系的等效重力
    void step(const glm::dvec3& gEff, const BowlShape& bowl, const SoupParams& p, double dt);

    const State& state() const { return m_s; }
    double volume(const BowlShape& bowl) const;   // 当前体积 m³
    double initialVolume() const { return m_v0; }
    double fraction(const BowlShape& bowl) const;  // 剩余比例 0..1（完好度）

    // 汤面几何（给渲染用）：交线圆的圆心（水平面上）、半径、汤面在圆心处的高度（从碗底算起）
    static glm::dvec2 footprintCenter(const State& s, const BowlShape& bowl);
    static double footprintRadius(const State& s, const BowlShape& bowl);
    static double surfaceHeightAt(const State& s, const BowlShape& bowl, const glm::dvec2& xz);

    // 一阶晃动角频率 ω（rad/s）：ω² = |g|·k·tanh(k·h̄)，k = 1.841/ρ，h̄ = d/2
    static double sloshOmega(double d, double gMag, const BowlShape& bowl, double freqScale);
    // 体积公式（静态函数，便于测试）
    static double volumeOf(double d, const BowlShape& bowl);

    static constexpr double kMaxSubDt = 1.0 / 240.0;  // 箱内子步（tech-spec §3）

private:
    void spillOverRim(const BowlShape& bowl, const SoupParams& p, double gMag, double h);
    State m_s;
    double m_v0 = 0;
};

}  // namespace box
