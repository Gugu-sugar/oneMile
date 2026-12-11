#include "box/stain.h"

#include <algorithm>
#include <cmath>

namespace box {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMinGy = 1.0;     // |g_y| 的下限（和汤相同）：接近失重时落地时间不至于无穷大
constexpr double kSplatExtent = 3.5;  // 斑点画到 3.5σ 为止，外面的量不到 0.3%
}  // namespace

void Stain::reset(double halfWidth, double keepOut, double fallHeight) {
    m_halfWidth = halfWidth;
    m_keepOut = keepOut;
    m_fallHeight = fallHeight;
    m_cellSize = 2.0 * halfWidth / kGrid;
    m_cells.assign(static_cast<size_t>(kGrid) * kGrid, 0.0);
    m_wetCells = 0;
    m_volume = m_peak = 0.0;
    m_moment = glm::dvec2(0.0);
    m_bins = std::max(1, static_cast<int>(std::ceil(2.0 * halfWidth / kMergeSize)));
    m_binToPending.assign(static_cast<size_t>(m_bins) * m_bins, -1);
    m_usedBins.clear();
    m_pending.clear();
    m_recent.clear();
    m_history.clear();
    ++m_generation;
}

// 从碗沿平抛到箱底（箱子坐标系里看，「重力」就是等效重力 g_eff）：
//   下落时间 t = √(2H / |g_y|)
//   落点     p = p₀ + u·t + ½·g_水平·t²      u：沿碗沿径向的流出速度
//   落地速度 v = u + g_水平·t
// 刹车时 g_eff 朝前（-z），汤就往前飘；左转时 g_eff 朝右（+x），汤就往右飘。
//
// 流出方向取径向，不用溢出事件里的 dir：高度场的管道只有 x、z 两个方向，
// 斜 45° 的碗沿流出的汤会被分成两瓣，湿痕会呈十字形。
Stain::Landing Stain::landing(const glm::dvec2& rimPos, double speed, const glm::dvec3& gEff, double fallHeight,
                              double halfWidth, double keepOut) {
    const double r0 = glm::length(rimPos);
    const glm::dvec2 radial = r0 > 1e-9 ? rimPos / r0 : glm::dvec2(1.0, 0.0);
    const double t = std::sqrt(2.0 * fallHeight / std::max(-gEff.y, kMinGy));
    const glm::dvec2 gh(gEff.x, gEff.z);

    Landing out;
    out.vel = radial * speed + gh * t;
    out.pos = rimPos + radial * speed * t + 0.5 * gh * t * t;

    // 落点不能在碗脚里面（碗是实心挡着的），也不能穿出箱壁
    const double r = glm::length(out.pos);
    if (r < keepOut) out.pos = (r > 1e-9 ? out.pos / r : radial) * keepOut;
    out.pos = glm::clamp(out.pos, glm::dvec2(-halfWidth), glm::dvec2(halfWidth));
    return out;
}

void Stain::deposit(const SoupSwe::SpillEvent& e, const glm::dvec3& gEff, const StainParams& p) {
    if (e.volume <= 0.0) return;
    const Landing l = landing(e.pos, e.speed, gEff, m_fallHeight, m_halfWidth, m_keepOut);
    depositAt(l.pos, l.vel, e.volume, p);
}

void Stain::depositAt(const glm::dvec2& pos, const glm::dvec2& vel, double volume, const StainParams& p) {
    if (volume <= 0.0) return;
    const double v = glm::length(vel);

    StainSplat s;
    s.pos = glm::vec2(pos);
    s.dir = v > 1e-6 ? glm::vec2(vel / v) : glm::vec2(1.0f, 0.0f);
    s.sigmaAcross = static_cast<float>(p.sigma);
    s.sigmaAlong = static_cast<float>(p.sigma * (1.0 + p.stretch * v));
    s.volume = static_cast<float>(volume);

    m_volume += volume;
    m_moment += pos * volume;
    addToGrid(s);
    enqueue(s);
    m_recent.push_back(s);
    m_history.push_back(s);
}

// 二维高斯斑点：厚度 w(a, b) = V / (2π·σ_沿·σ_横) · exp(−a²/(2σ_沿²) − b²/(2σ_横²))
// a、b 是相对斑点中心、沿拉长方向和垂直方向的距离。对全平面积分正好等于体积 V。
void Stain::addToGrid(const StainSplat& s) {
    const double sa = s.sigmaAlong, sc = s.sigmaAcross;
    if (sa <= 0.0 || sc <= 0.0) return;
    const double amp = s.volume / (2.0 * kPi * sa * sc);
    const double reach = kSplatExtent * std::max(sa, sc);
    const glm::dvec2 c(s.pos), d(s.dir);
    const auto toCell = [&](double x) { return static_cast<int>(std::floor((x + m_halfWidth) / m_cellSize)); };
    const int i0 = std::max(0, toCell(c.x - reach)), i1 = std::min(kGrid - 1, toCell(c.x + reach));
    const int j0 = std::max(0, toCell(c.y - reach)), j1 = std::min(kGrid - 1, toCell(c.y + reach));
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const glm::dvec2 q((i + 0.5) * m_cellSize - m_halfWidth - c.x, (j + 0.5) * m_cellSize - m_halfWidth - c.y);
            const double a = glm::dot(q, d) / sa;
            const double b = (q.y * d.x - q.x * d.y) / sc;
            const double e2 = a * a + b * b;
            if (e2 > kSplatExtent * kSplatExtent) continue;
            double& w = m_cells[static_cast<size_t>(j) * kGrid + i];
            const bool wasDry = w < kWetFilm;
            w += amp * std::exp(-0.5 * e2);
            if (wasDry && w >= kWetFilm) ++m_wetCells;
            m_peak = std::max(m_peak, w);
        }
}

// 排进待画队列。同一个 4 mm 小格子里已有斑点时，按体积加权合并成一块：
// 斑点比这个格子大得多（σ ≈ 9 mm），合并后看不出区别，还能减少 R16F 累加很小的量时的舍入损失。
void Stain::enqueue(const StainSplat& s) {
    const auto toBin = [&](float x) {
        return std::clamp(static_cast<int>(std::floor((x + m_halfWidth) / kMergeSize)), 0, m_bins - 1);
    };
    const int bin = toBin(s.pos.y) * m_bins + toBin(s.pos.x);
    int& slot = m_binToPending[bin];
    if (slot < 0) {
        slot = static_cast<int>(m_pending.size());
        m_pending.push_back(s);
        m_usedBins.push_back(bin);
        return;
    }
    StainSplat& m = m_pending[slot];
    const float total = m.volume + s.volume;
    const float t = total > 0.0f ? s.volume / total : 0.5f;
    m.pos = glm::mix(m.pos, s.pos, t);
    const glm::vec2 dir = glm::mix(m.dir, s.dir, t);
    const float len = glm::length(dir);
    if (len > 1e-5f) m.dir = dir / len;
    m.sigmaAlong = glm::mix(m.sigmaAlong, s.sigmaAlong, t);
    m.sigmaAcross = glm::mix(m.sigmaAcross, s.sigmaAcross, t);
    m.volume = total;
}

void Stain::clearPending() {
    for (const int b : m_usedBins) m_binToPending[b] = -1;
    m_usedBins.clear();
    m_pending.clear();
}

double Stain::gridVolume() const {
    double sum = 0.0;
    for (const double w : m_cells) sum += w;
    return sum * m_cellSize * m_cellSize;
}

void SpillWarning::reset() {
    m_active = false;
    m_heldFor = m_level = m_levelPrev = 0.0;
}

void SpillWarning::update(double gap, const SpillWarningParams& p, double dt) {
    if (gap < p.gapOn) {
        // 液面还在危险区：一直重新计时，最短持续时间从最后一次危险算起
        m_active = true;
        m_heldFor = 0.0;
    } else if (m_active) {
        m_heldFor += dt;
        if (gap > p.gapOn + p.gapRelease && m_heldFor >= p.hold) m_active = false;
    }
    // 一阶低通的精确解：结果与步长无关
    m_levelPrev = m_level;
    const double target = m_active ? 1.0 : 0.0;
    const double tau = std::max(m_active ? p.fadeIn : p.fadeOut, 1e-4);
    m_level += (target - m_level) * (1.0 - std::exp(-dt / tau));
}

}  // namespace box

namespace box {

void Stain::restoreFrom(const Stain& snap) {
    const unsigned gen = std::max(m_generation, snap.m_generation);
    *this = snap;
    m_generation = gen + 1;
    clearPending();
    m_recent.clear();
    for (const StainSplat& s : m_history) enqueue(s);
}

}  // namespace box
