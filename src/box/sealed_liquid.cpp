#include "box/sealed_liquid.h"

#include <algorithm>
#include <cmath>

namespace box {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kJ1Zero = 1.841;  // J₁′ 的第一个零点：圆柱一阶晃动模态的波数 k = 1.841 / R
}  // namespace

double SealedLiquid::omega(double gMag, double meanDepth, double radius) {
    const double k = kJ1Zero / radius;
    return std::sqrt(std::max(0.0, gMag * k * std::tanh(k * std::max(meanDepth, 0.0))));
}

void SealedLiquid::reset(const SealedLiquidParams& p) {
    m_h = p.lidY * std::clamp(p.fill, 0.0, 1.0);
    m_v0 = m_v = m_h * kPi * p.radius * p.radius;
    m_leaked = 0.0;
    m_m = m_mRate = glm::dvec2(0.0);
    m_leaks.clear();
}

glm::dvec2 SealedLiquid::openingPoint(const SealedLiquidParams& p) const {
    if (!p.rimGap) return p.hole;
    // 盖缝：r = R 那一圈上，液面最高的点在斜率方向上；没有斜率时随便取一个（这时也不会漏）
    const double s = glm::length(m_m);
    return s > 1e-12 ? m_m / s * p.radius : glm::dvec2(p.radius, 0.0);
}

double SealedLiquid::gapAtOpening(const SealedLiquidParams& p) const { return p.lidY - surfaceAt(openingPoint(p)); }

void SealedLiquid::step(const glm::dvec3& gEff, const SealedLiquidParams& p, double dt) {
    m_leaks.clear();
    if (m_v <= 0.0 || p.radius <= 0.0) return;
    const double area = kPi * p.radius * p.radius;
    const double gMag = glm::length(gEff);
    // 平衡斜率：液面垂直于 g。|g_y| 太小（失重、翻倒）时夹住，免得斜率发散
    const double gy = std::max(std::abs(gEff.y), 0.5);
    const glm::dvec2 mEq(gEff.x / gy, gEff.z / gy);
    // 斜率的上限：液面一侧碰到底、另一侧顶到盖子以后，平面模型就不再成立；夹在「一侧液深为 0」以内
    const double mMax = std::max(m_h, 1e-4) / p.radius;

    Leak acc;
    double t = 0.0;
    while (t < dt - 1e-12) {
        const double h = std::min(kSubDt, dt - t);
        t += h;
        // 半隐式欧拉：先更新斜率的速度，再用新速度更新斜率（和 T005 一样，阻尼振子长期不发散）
        const double w = omega(gMag, m_h, p.radius);
        m_mRate += (-w * w * (m_m - mEq) - 2.0 * p.damping * w * m_mRate) * h;
        m_m += m_mRate * h;
        const double s = glm::length(m_m);
        if (s > mMax) {
            m_m *= mMax / s;
            m_mRate = glm::dvec2(0.0);  // 撞到极限：这个方向上的速度没了（像液体拍在盖子上）
        }
        // 小孔出流：开口处液面高过盖子且超过密封门槛 crackHead 才顶开盖缝渗漏
        const glm::dvec2 o = openingPoint(p);
        const double dh = surfaceAt(o) - p.lidY - std::max(p.crackHead, 0.0);
        if (dh > 0.0 && p.holeArea > 0.0) {
            const double vOut = std::sqrt(2.0 * gMag * dh);
            const double q = p.cd * p.holeArea * vOut;
            const double dv = std::min(q * h, m_v);
            m_v -= dv;
            m_leaked += dv;
            m_h = m_v / area;
            acc.volume += dv;
            acc.at += o * dv;     // 按体积加权的平均位置
            acc.speed += vOut * dv;
        }
    }
    if (acc.volume > 0.0) {
        acc.at /= acc.volume;
        acc.speed /= acc.volume;
        m_leaks.push_back(acc);
    }
}

}  // namespace box
