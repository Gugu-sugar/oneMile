#include "box/soup_swe.h"

#include <algorithm>
#include <cmath>

namespace box {
namespace {
constexpr double kG = 9.81;
constexpr double kMinGy = 1.0;   // |g_y| 的下限（和 v0 相同）：箱子接近失重或倒扣时，不让压力项消失或反号
constexpr double kSqrt2 = 1.4142135623730951;
// 稳定条件（CFL）：显式格式里一格只和邻居交换水，「消息」一步最多传一格；
// 真实的波速 c = √(g·h) 一步跑的距离必须小于它，二维下是 c·dt·√2 < Δx。kCfl 是留的余量。
constexpr double kCfl = 0.5;
constexpr int kMaxSub = 8;         // 每个 240 Hz 子步最多再切几小步
constexpr double kMaxCourant = 0.5;  // 流速上限：一小步里水最多走半格
}  // namespace

void SoupSwe::reset(const BowlShape& bowl, const SoupParams& p, int gridN) {
    m_bowl = bowl;
    m_n = std::clamp(gridN, 4 * kMargin, 256);
    const int n = m_n;
    const double R = bowl.radius, a = bowl.a();
    m_dx = 2.0 * R / (n - 2 * kMargin);

    m_b.assign(static_cast<size_t>(n) * n, bowl.depth);
    m_h.assign(static_cast<size_t>(n) * n, 0.0);
    m_inside.assign(static_cast<size_t>(n) * n, 0);
    m_k.assign(static_cast<size_t>(n) * n, 1.0);
    m_qx.assign(static_cast<size_t>(n + 1) * n, 0.0);
    m_qz.assign(static_cast<size_t>(n) * (n + 1), 0.0);
    m_cells.clear();
    m_fx.clear();
    m_fz.clear();
    m_rim.clear();

    // 碗底和初始水深：静止时汤面是水平面 y = fill·D，水深 = 汤面 − 碗底
    const double level = std::clamp(p.fill, 0.0, 1.0) * bowl.depth;
    double sum = 0;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const glm::dvec2 c = cellCenter(i, j);
            const double r2 = glm::dot(c, c);
            if (r2 > R * R) continue;  // 碗外：不存水
            const int k = idx(i, j);
            m_inside[k] = 1;
            m_b[k] = a * r2;
            m_h[k] = std::max(0.0, level - m_b[k]);
            sum += m_h[k];
            m_cells.push_back(k);
        }
    m_v0 = sum * m_dx * m_dx;
    m_spilled = m_added = 0;

    // 管道表：碗内↔碗内是普通管道；碗内↔碗外是碗沿。四周留了 kMargin 格，所以网格最外一圈的管道用不到
    for (int j = 0; j < n; ++j)
        for (int i = 1; i < n; ++i) {
            const int L = idx(i - 1, j), Rc = idx(i, j), q = j * (n + 1) + i;
            const glm::dvec2 pos((i - 0.5 * n) * m_dx, (j + 0.5 - 0.5 * n) * m_dx);
            if (m_inside[L] && m_inside[Rc]) m_fx.push_back({q, L, Rc});
            else if (m_inside[L]) m_rim.push_back({q, L, 0, +1.0, pos});
            else if (m_inside[Rc]) m_rim.push_back({q, Rc, 0, -1.0, pos});
        }
    for (int j = 1; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const int D = idx(i, j - 1), U = idx(i, j), q = j * n + i;
            const glm::dvec2 pos((i + 0.5 - 0.5 * n) * m_dx, (j - 0.5 * n) * m_dx);
            if (m_inside[D] && m_inside[U]) m_fz.push_back({q, D, U});
            else if (m_inside[D]) m_rim.push_back({q, D, 1, +1.0, pos});
            else if (m_inside[U]) m_rim.push_back({q, U, 1, -1.0, pos});
        }
    m_rimVol.assign(m_rim.size(), 0.0);
    m_rimSpeed.assign(m_rim.size(), 0.0);
    m_rimHead.assign(m_rim.size(), 0.0);
    m_events.clear();
    m_lastSub = 0;
}

double SoupSwe::gridVolume() const {
    double sum = 0;
    for (const int c : m_cells) sum += m_h[c];
    return sum * m_dx * m_dx;
}

// 一个小步。gx、gz：水平驱动加速度；gw：压力项用的重力（|g_y|）；gMag：|g_eff|（碗沿流速上限用）
void SoupSwe::substep(double gx, double gz, double gw, double gMag, const SoupParams& p, double dt, double decay) {
    const double spillCoeff = p.spillCoeff;
    const double filmDrag = 3.0 * p.viscosity;
    const double invDx = 1.0 / m_dx;
    const double uMax = kMaxCourant * m_dx / dt;

    // ---- 1) 加速管道里的水 ----
    // 线性化的动量方程（每单位宽度的流量 q = 水深 × 流速）：
    //   ∂q/∂t = h_f · ( g_w · (η_a − η_b)/Δx + g_水平 )
    //   · 第一项：两边汤面的高度差 → 压力差。它决定波速 c = √(g_w·h)。
    //   · 第二项：等效重力的水平分量（刹车、转弯）。两项相消时汤面斜率 = g_水平/g_w，就是 v0 的目标斜率。
    //   · h_f：管道处的水深 = 较高的汤面 − 较高的碗底。一边是干的、且碗壁比另一边的汤面还高时 h_f ≤ 0，
    //     水过不去。汤在碗壁上的水线就靠这一条自然地进退。
    //   · 两种阻力：
    //       decay = e^(−k·dt)：整体阻尼，让晃动和波纹在几秒内停下来（soup.damping）；
    //       薄层摩擦 1/(1 + dt·3ν/h_f²)：贴着碗壁的薄水层流不动。来源是薄膜流的层流阻力
    //       （速度沿深度是抛物线分布时，阻力 = 3ν·u/h²）。水深 1 cm 时它几乎为 0，
    //       水深 0.3 mm 时很大，所以只管住水线附近那层薄膜，不影响整碗汤的晃动。隐式写法，再大也稳定。
    auto accelerate = [&](const std::vector<Face>& faces, std::vector<double>& qs, double gh) {
        for (const Face& f : faces) {
            const double etaA = m_b[f.a] + m_h[f.a], etaB = m_b[f.b] + m_h[f.b];
            const double hf = std::max(etaA, etaB) - std::max(m_b[f.a], m_b[f.b]);
            double& q = qs[f.q];
            if (hf <= 0.0) {
                q = 0.0;
                continue;
            }
            q = (q + dt * hf * (gw * (etaA - etaB) * invDx + gh)) * decay / (1.0 + dt * filmDrag / (hf * hf));
            const double lim = hf * uMax;
            q = std::clamp(q, -lim, lim);
        }
    };
    accelerate(m_fx, m_qx, gx);
    accelerate(m_fz, m_qz, gz);

    // ---- 平滑流量：q += dt·ν_s·∇²q（把每根管道的流量往它四个同向邻居的平均值拉一点）----
    // 这个方法没有对流项，重力很弱（颠到接近失重）时也没有压力去抹平汤面，一两格大小的锯齿会留下来。
    // 加一点扩散：对波长为 λ 的起伏，衰减速率 ≈ ν_s·(2π/λ)²。两格宽的锯齿（λ = 2Δx）衰减速率约 20 s⁻¹（0.1 秒剩 1/8），
    // 整碗的晃动（λ ≈ 碗的直径）每秒只衰减约 2%，所以晃动频率和洒出量基本不变。
    // 只改流量、不改水深，所以不影响体积守恒。先拷贝一份再算，结果与遍历顺序无关。
    if (p.smoothing > 0.0) {
        const double c = p.smoothing * dt * invDx * invDx;
        const int sx = m_n + 1, sz = m_n;  // qx、qz 数组里「上下相邻」的下标间隔
        m_tmp = m_qx;
        for (const Face& f : m_fx)
            m_qx[f.q] += c * (m_tmp[f.q - 1] + m_tmp[f.q + 1] + m_tmp[f.q - sx] + m_tmp[f.q + sx] - 4.0 * m_tmp[f.q]);
        m_tmp = m_qz;
        for (const Face& f : m_fz)
            m_qz[f.q] += c * (m_tmp[f.q - 1] + m_tmp[f.q + 1] + m_tmp[f.q - sz] + m_tmp[f.q + sz] - 4.0 * m_tmp[f.q]);
    }

    // ---- 碗沿：一道高 D 的坎，汤面高出它的部分 H 才能往外流 ----
    // 流速上限取临界流速 C·√(|g|·H)（宽顶堰），和 v0 的溢出公式是同一个物理（D017）：
    // 越过碗沿的汤以有限的速度流走，晃动摆回来之前只来得及流掉一部分。
    for (size_t k = 0; k < m_rim.size(); ++k) {
        const RimFace& f = m_rim[k];
        const double H = m_b[f.cell] + m_h[f.cell] - m_bowl.depth;
        m_rimHead[k] = H;
        double& q = (f.axis == 0 ? m_qx : m_qz)[f.q];
        if (H <= 0.0) {
            q = 0.0;
            continue;
        }
        const double gOut = f.sign * (f.axis == 0 ? gx : gz);  // 水平驱动沿「往外」方向的分量
        double qOut = (f.sign * q + dt * H * (gw * H * invDx + gOut)) * decay;
        const double cap = H * std::min(spillCoeff * std::sqrt(gMag * H), uMax);
        qOut = std::clamp(qOut, 0.0, cap);  // 只出不进：碗外没有汤可以流回来
        q = f.sign * qOut;
    }

    // ---- 2) 限流：保证没有格子流出的水比它有的还多 ----
    // 每格算一个系数 K ≤ 1，把它所有「流出」的管道乘上 K。一根管道只会是其中一格的出水管，
    // 所以结果与遍历顺序无关。（Mei 2007 的 K 系数）
    const int n = m_n;
    const double availScale = m_dx / dt;  // 水深 h → 这一小步最多能流出的流量之和
    for (const int c : m_cells) {
        const int j = c / n, i = c - j * n;
        const double qL = m_qx[j * (n + 1) + i], qR = m_qx[j * (n + 1) + i + 1];
        const double qD = m_qz[j * n + i], qU = m_qz[(j + 1) * n + i];
        const double out = std::max(qR, 0.0) + std::max(-qL, 0.0) + std::max(qU, 0.0) + std::max(-qD, 0.0);
        const double avail = m_h[c] * availScale;
        m_k[c] = out > avail ? avail / out : 1.0;
    }
    for (const Face& f : m_fx) {
        double& q = m_qx[f.q];
        q *= m_k[q > 0.0 ? f.a : f.b];
    }
    for (const Face& f : m_fz) {
        double& q = m_qz[f.q];
        q *= m_k[q > 0.0 ? f.a : f.b];
    }
    for (const RimFace& f : m_rim) (f.axis == 0 ? m_qx : m_qz)[f.q] *= m_k[f.cell];

    // ---- 3) 搬水：每格的水深变化 = (流入 − 流出)·dt/Δx ----
    // 同一根管道的流量从一格减掉、原样加到另一格，所以 Σh 不变（只有浮点舍入）
    const double s = dt * invDx;
    for (const int c : m_cells) {
        const int j = c / n, i = c - j * n;
        const double h = m_h[c] + s * (m_qx[j * (n + 1) + i] - m_qx[j * (n + 1) + i + 1] + m_qz[j * n + i] -
                                       m_qz[(j + 1) * n + i]);
        m_h[c] = h > 0.0 ? h : 0.0;  // 限流后理论上 ≥ 0，这里只截掉舍入产生的 −1e-19 量级
    }

    // ---- 4) 记账：流过碗沿的体积 = |q|·Δx·dt ----
    for (size_t k = 0; k < m_rim.size(); ++k) {
        const RimFace& f = m_rim[k];
        const double qOut = f.sign * (f.axis == 0 ? m_qx : m_qz)[f.q];
        if (qOut <= 0.0) continue;
        const double v = qOut * m_dx * dt;
        m_spilled += v;
        m_rimVol[k] += v;
        m_rimSpeed[k] = std::max(m_rimSpeed[k], qOut / m_rimHead[k]);  // 流速 = 流量 ÷ 水头（qOut > 0 时 H > 0）
    }
}

void SoupSwe::step(const glm::dvec3& gEff, const SoupParams& p, double dt) {
    std::fill(m_rimVol.begin(), m_rimVol.end(), 0.0);
    std::fill(m_rimSpeed.begin(), m_rimSpeed.end(), 0.0);
    m_events.clear();
    if (m_cells.empty() || volume() <= 0.0) return;

    // soup.freq_scale：把汤的「反应速度」整体放大 fs² 倍（压力和水平驱动一起乘，平衡斜率不变，晃动频率 × fs）
    const double fs2 = p.freqScale * p.freqScale;
    const double gyMag = std::max(-gEff.y, kMinGy);
    const double gMag = std::max(glm::length(gEff), kMinGy);
    const double gx = fs2 * gEff.x, gz = fs2 * gEff.z;
    // 阻尼：q 按 e^(−k·t) 衰减 → 晃动幅度按 e^(−k·t/2) 衰减。k = 2ζω₀ 时等价于阻尼比 ζ 的弹簧（和 v0 的含义相同）。
    // ω₀ = √(2·g·a)：抛物面碗里汤面整体来回晃的角频率（Thacker 1981 的精确解，与汤量无关）
    const double omega0 = p.freqScale * std::sqrt(2.0 * kG * m_bowl.a());
    const double drag = 2.0 * p.damping * omega0;

    const int n240 = std::max(1, static_cast<int>(std::ceil(dt / kMaxSubDt - 1e-9)));
    const double h240 = dt / n240;
    for (int s = 0; s < n240; ++s) {
        // 按当前最深的地方算波速，决定这个子步再切几小步
        double hMax = 1e-6;
        for (const int c : m_cells) hMax = std::max(hMax, m_h[c]);
        double gw = fs2 * gyMag;
        const double c0 = std::sqrt(gw * hMax);
        const int m = std::clamp(static_cast<int>(std::ceil(h240 * c0 * kSqrt2 / (kCfl * m_dx))), 1, kMaxSub);
        const double dts = h240 / m;
        // 切到上限还不够（极端颠簸）：把压力项的重力压到稳定上限，宁可波慢一点也不发散
        const double cStable = kCfl * m_dx / (dts * kSqrt2);
        if (c0 > cStable) gw = cStable * cStable / hMax;
        const double decay = std::exp(-drag * dts);
        for (int k = 0; k < m; ++k) substep(gx, gz, gw, gMag, p, dts, decay);
        m_lastSub = m;
    }

    for (size_t k = 0; k < m_rim.size(); ++k) {
        if (m_rimVol[k] <= 0.0) continue;
        const RimFace& f = m_rim[k];
        const glm::dvec2 dir = f.axis == 0 ? glm::dvec2(f.sign, 0.0) : glm::dvec2(0.0, f.sign);
        m_events.push_back({f.pos, dir, m_rimVol[k], m_rimSpeed[k]});
    }
}

int SoupSwe::cellAt(const glm::dvec2& xz) const {
    if (m_n == 0) return -1;
    const int i = static_cast<int>(std::floor(xz.x / m_dx + 0.5 * m_n));
    const int j = static_cast<int>(std::floor(xz.y / m_dx + 0.5 * m_n));
    if (i < 0 || j < 0 || i >= m_n || j >= m_n) return -1;
    return idx(i, j);
}

double SoupSwe::surfaceAt(const glm::dvec2& xz) const {
    const int c = cellAt(xz);
    if (c < 0 || !m_inside[c]) return m_bowl.depth;
    return m_b[c] + m_h[c];
}

glm::dvec2 SoupSwe::velocityAt(const glm::dvec2& xz) const {
    const int c = cellAt(xz);
    if (c < 0 || !m_inside[c] || m_h[c] < kWetDepth) return glm::dvec2(0.0);
    const int n = m_n, j = c / n, i = c - j * n;
    const double qx = 0.5 * (m_qx[j * (n + 1) + i] + m_qx[j * (n + 1) + i + 1]);
    const double qz = 0.5 * (m_qz[j * n + i] + m_qz[(j + 1) * n + i]);
    return glm::dvec2(qx, qz) / m_h[c];
}

double SoupSwe::addVolume(const glm::dvec2& xz, double v) {
    const int c = cellAt(xz);
    if (c < 0 || !m_inside[c]) return 0.0;
    const double area = m_dx * m_dx;
    const double dh = std::max(v / area, -m_h[c]);
    m_h[c] += dh;
    m_added += dh * area;
    return dh * area;
}

SoupSwe::SurfaceFit SoupSwe::fitPlane() const {
    // 最小二乘平面 η ≈ ē + m·(x − x̄, z − z̄)：对有汤的格子求均值和协方差，解 2×2 方程
    SurfaceFit fit;
    double sx = 0, sz = 0, se = 0;
    int cnt = 0;
    const int n = m_n;
    for (const int c : m_cells) {
        if (m_h[c] < kWetDepth) continue;
        const glm::dvec2 p = cellCenter(c % n, c / n);
        sx += p.x;
        sz += p.y;
        se += m_b[c] + m_h[c];
        ++cnt;
    }
    fit.wetCells = cnt;
    if (cnt < 3) return fit;
    const double mx = sx / cnt, mz = sz / cnt, me = se / cnt;
    double cxx = 0, czz = 0, cxz = 0, cxe = 0, cze = 0;
    for (const int c : m_cells) {
        if (m_h[c] < kWetDepth) continue;
        const glm::dvec2 p = cellCenter(c % n, c / n);
        const double dx = p.x - mx, dz = p.y - mz, de = m_b[c] + m_h[c] - me;
        cxx += dx * dx;
        czz += dz * dz;
        cxz += dx * dz;
        cxe += dx * de;
        cze += dz * de;
    }
    const double det = cxx * czz - cxz * cxz;
    if (det > 1e-18) fit.slope = glm::dvec2(cxe * czz - cze * cxz, cze * cxx - cxe * cxz) / det;
    fit.level = me - fit.slope.x * mx - fit.slope.y * mz;
    double res = 0;
    for (const int c : m_cells) {
        if (m_h[c] < kWetDepth) continue;
        const glm::dvec2 p = cellCenter(c % n, c / n);
        const double r = m_b[c] + m_h[c] - (fit.level + fit.slope.x * p.x + fit.slope.y * p.y);
        res += r * r;
    }
    fit.rippleRms = std::sqrt(res / cnt);
    return fit;
}

double SoupSwe::rimGap(double minDepth) const {
    double top = 0;
    for (const int c : m_cells)
        if (m_h[c] >= minDepth) top = std::max(top, m_b[c] + m_h[c]);
    return m_bowl.depth - top;
}

}  // namespace box
