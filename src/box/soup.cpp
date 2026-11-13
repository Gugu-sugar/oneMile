#include "box/soup.h"

#include <algorithm>
#include <cmath>

namespace box {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;
constexpr double kMinGy = 1.0;  // |g_y| 的下限：箱子几乎失重或倒扣时，避免目标斜率除以 0
}  // namespace

double BowlShape::fullVolume() const { return kPi * depth * radius * radius / 2.0; }

double Soup::volumeOf(double d, const BowlShape& bowl) {
    // 平面与抛物面 y = a r² 之间的体积：把平面写成 y = m·x + c，配方得
    //   m·x + c − a r² = d − a·|x − m/(2a)|²，d = c + |m|²/(4a)
    // 所以在以 m/(2a) 为圆心、半径 √(d/a) 的圆上积分 (d − a ρ²)，结果 π d²/(2a)，与 m 无关
    return d > 0 ? kPi * d * d / (2.0 * bowl.a()) : 0.0;
}

double Soup::volume(const BowlShape& bowl) const { return volumeOf(m_s.d, bowl); }

double Soup::fraction(const BowlShape& bowl) const { return m_v0 > 0 ? volume(bowl) / m_v0 : 0.0; }

glm::dvec2 Soup::footprintCenter(const State& s, const BowlShape& bowl) { return s.slope / (2.0 * bowl.a()); }

double Soup::footprintRadius(const State& s, const BowlShape& bowl) {
    return s.d > 0 ? std::sqrt(s.d / bowl.a()) : 0.0;
}

double Soup::surfaceHeightAt(const State& s, const BowlShape& bowl, const glm::dvec2& xz) {
    const double c = s.d - glm::dot(s.slope, s.slope) / (4.0 * bowl.a());
    return glm::dot(s.slope, xz) + c;
}

double Soup::sloshOmega(double d, double gMag, const BowlShape& bowl, double freqScale) {
    // 圆柱容器的一阶晃动模态（Lamb《Hydrodynamics》）：ω² = g·k·tanh(k·h)，k = j'₁₁/半径，j'₁₁ ≈ 1.841。
    // 碗不是圆柱，这里用「汤面半径 ρ」和「平均深度 h̄ = V/(πρ²) = d/2」近似，量级正确，再用 freqScale 微调
    const double rho = std::max(std::sqrt(std::max(d, 1e-9) / bowl.a()), 1e-4);
    const double k = 1.841 / rho;
    const double hbar = std::max(d, 1e-9) / 2.0;
    return freqScale * std::sqrt(gMag * k * std::tanh(k * hbar));
}

void Soup::reset(const BowlShape& bowl, const SoupParams& p) {
    m_s = State{};
    m_s.d = std::clamp(p.fill, 0.0, 1.0) * bowl.depth;  // 静止时 d 就是汤深
    m_v0 = volume(bowl);
}

void Soup::spillOverRim(const BowlShape& bowl, const SoupParams& p, double gMag, double h) {
    // 1) 碗最多能留住多少：交线圆（圆心 m/(2a)，半径 √(d/a)）刚好内切碗口（半径 R）时，
    //    √(dMax/a) = R − |m|/(2a)  →  dMax = a·(R − |m|/(2a))²；比碗沿还陡时 dMax = 0
    const double a = bowl.a();
    const double R = bowl.radius, D = bowl.depth;
    const double mLen = glm::length(m_s.slope);
    const double room = R - mLen / (2.0 * a);
    const double dMax = room > 0 ? a * room * room : 0.0;
    if (m_s.d <= dMax) return;

    // 2) 超出的部分不是瞬间消失，而是从碗沿「流」出去（宽顶堰公式）：Q = C·b·√|g|·H^{3/2}
    //    H：越过碗沿的「水头」，用 d − dMax 近似。汤面水平时 dMax = D，H = d − D，正好是汤面高出碗沿的高度；
    //       倾斜时它随超出量单调增大；斜到交线圆整个跑出碗口时（dMax = 0）H = d，整碗往外倒。
    //    b：汤面高出碗沿的那段弧长。碗沿在 r = R、高 D，汤面在碗沿方位 φ 处高 c + |m|R·cosφ，
    //       高出碗沿的范围 φ < φ₀ = acos((D − c)/(|m|R))，b = 2Rφ₀；几何上算不出时（整体倒出）取半圈 πR。
    //    这样，晃动摆回来之前只来得及流掉一部分，和真实的一碗汤一样
    const double c = m_s.d - mLen * mLen / (4.0 * a);
    const double H = m_s.d - dMax;
    double phi0 = kPi;
    if (mLen * R > 1e-12) phi0 = std::acos(std::clamp((D - c) / (mLen * R), -1.0, 1.0));
    const double b = phi0 > 1e-6 ? 2.0 * R * phi0 : kPi * R;
    const double q = p.spillCoeff * b * std::sqrt(gMag) * std::pow(H, 1.5);

    // 3) 本子步流出 q·h，但不会流到比 dMax 还低（那部分在碗沿以下，流不出去）。d 只降不升 → 体积只减不增
    const double vNew = std::max(volumeOf(m_s.d, bowl) - q * h, volumeOf(dMax, bowl));
    m_s.d = std::sqrt(2.0 * a * vNew / kPi);  // V = π d²/(2a) 反解
}

void Soup::step(const glm::dvec3& gEff, const BowlShape& bowl, const SoupParams& p, double dt) {
    if (m_s.d <= 0) return;  // 洒光了
    // 目标斜率：汤面垂直于 g_eff。平面 y = m·x 的法线 ∝ (−mₓ, 1, −m_z)，令它 ∥ −g_eff 得 m* = (gₓ, g_z)/|g_y|
    const double gy = std::max(-gEff.y, kMinGy);
    const glm::dvec2 target(gEff.x / gy, gEff.z / gy);
    const double gMag = glm::length(gEff);

    const int n = std::max(1, static_cast<int>(std::ceil(dt / kMaxSubDt - 1e-9)));
    const double h = dt / n;
    for (int i = 0; i < n; ++i) {
        // 阻尼弹簧：m̈ = ω²(m* − m) − 2ζω·ṁ（半隐式欧拉：先速度后位置）
        const double w = sloshOmega(m_s.d, gMag, bowl, p.freqScale);
        const glm::dvec2 acc = w * w * (target - m_s.slope) - 2.0 * p.damping * w * m_s.slopeRate;
        m_s.slopeRate += acc * h;
        m_s.slope += m_s.slopeRate * h;
        spillOverRim(bowl, p, gMag, h);
        if (m_s.d <= 1e-9) {
            m_s.d = 0;
            break;
        }
    }
}

}  // namespace box
