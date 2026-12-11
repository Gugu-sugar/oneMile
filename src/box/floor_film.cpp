#include "box/floor_film.h"

#include <algorithm>
#include <cmath>

#include "box/materials.h"

namespace box {
namespace {
constexpr double kSplatExtent = 3.5;  // 斑点铺到 3.5σ 为止（和 Stain 一样）
constexpr double kMinFace = 1e-9;     // 管道里能流的水深小于它就当没有（避免 3ν/h² 除以 0）
}  // namespace

void FloorFilm::reset(int n, double halfWidth, const FloorReliefParams& relief,
                      const std::function<bool(double, double)>& solid) {
    m_n = std::max(n, 2);
    m_hw = halfWidth;
    m_dx = 2.0 * halfWidth / m_n;
    const size_t cells = static_cast<size_t>(m_n) * m_n;
    m_h.assign(cells, 0.0);
    m_b.assign(cells, 0.0);
    m_solid.assign(cells, 0);
    m_wet.assign(cells, 0);
    m_advK.assign(cells, 1.0);
    m_out.assign(cells, 0.0);
    m_qx.assign(static_cast<size_t>(m_n + 1) * m_n, 0.0);
    m_qz.assign(static_cast<size_t>(m_n) * (m_n + 1), 0.0);
    m_ux.assign(m_qx.size(), 0.0);
    m_uz.assign(m_qz.size(), 0.0);
    m_wetCount = 0;
    m_meanSpeed = 0.0;
    m_lastSub = 0;
    m_moving = false;
    m_i0 = m_j0 = m_n;
    m_i1 = m_j1 = -1;
    ++m_version;

    for (int j = 0; j < m_n; ++j)
        for (int i = 0; i < m_n; ++i)
            if (solid && solid((i + 0.5) * m_dx - m_hw, (j + 0.5) * m_dx - m_hw)) m_solid[idx(i, j)] = 1;

    // 箱底起伏：周期分形噪声（4 层，周期 = 箱底宽 / 尺度，所以四边接得上——其实接不接得上都无所谓，箱壁挡着）
    if (relief.rms > 0.0) {
        const int period = std::max(1, static_cast<int>(std::lround(2.0 * halfWidth / std::max(relief.scale, 1e-4))));
        double mean = 0.0;
        for (int j = 0; j < m_n; ++j)
            for (int i = 0; i < m_n; ++i) {
                const float x = static_cast<float>((i + 0.5) / m_n * period);
                const float y = static_cast<float>((j + 0.5) / m_n * period);
                const double v = materials::fbm(x, y, period, period, 4, relief.seed);
                m_b[idx(i, j)] = v;
                mean += v;
            }
        mean /= static_cast<double>(cells);
        double var = 0.0;
        for (double& v : m_b) {
            v -= mean;
            var += v * v;
        }
        const double rms = std::sqrt(var / static_cast<double>(cells));
        const double k = rms > 1e-12 ? relief.rms / rms : 0.0;
        for (double& v : m_b) v *= k;
    }
    // 每格的前进门槛倍数：另一层噪声（换种子、尺度 pinScale），标准化后 1 + pinVar·z，下限 0.2
    if (relief.pinVar > 0.0) {
        const int period = std::max(1, static_cast<int>(std::lround(2.0 * halfWidth / std::max(relief.pinScale, 1e-4))));
        double mean = 0.0, var = 0.0;
        for (int j = 0; j < m_n; ++j)
            for (int i = 0; i < m_n; ++i) {
                const float x = static_cast<float>((i + 0.5) / m_n * period);
                const float y = static_cast<float>((j + 0.5) / m_n * period);
                const double v = materials::fbm(x, y, period, period, 3, relief.seed + 7919u);
                m_advK[idx(i, j)] = v;
                mean += v;
            }
        mean /= static_cast<double>(cells);
        for (const double v : m_advK) var += (v - mean) * (v - mean);
        const double sd = std::sqrt(var / static_cast<double>(cells));
        for (double& v : m_advK) v = std::max(0.2, 1.0 + relief.pinVar * (sd > 1e-12 ? (v - mean) / sd : 0.0));
    }
    // 中间下凹：四角 0，正中间 −sag（抛物面）
    if (relief.sag != 0.0)
        for (int j = 0; j < m_n; ++j)
            for (int i = 0; i < m_n; ++i) {
                const double x = (i + 0.5) * m_dx - m_hw, z = (j + 0.5) * m_dx - m_hw;
                m_b[idx(i, j)] -= relief.sag * (1.0 - (x * x + z * z) / (2.0 * m_hw * m_hw));
            }
}

void FloorFilm::markWet(int i, int j) {
    const size_t c = idx(i, j);
    if (!m_wet[c] && m_h[c] >= Stain::kWetFilm) {
        m_wet[c] = 1;
        ++m_wetCount;
    }
    if (m_h[c] > 0.0) {
        m_i0 = std::min(m_i0, i);
        m_i1 = std::max(m_i1, i);
        m_j0 = std::min(m_j0, j);
        m_j1 = std::max(m_j1, j);
    }
}

void FloorFilm::setDepth(int i, int j, double h) {
    m_h[idx(i, j)] = h;
    markWet(i, j);
    m_moving = true;
    ++m_version;
}

// 和 Stain::addToGrid 同一个椭圆高斯，只是权重最后按「没被挡住的格子」归一化：
// 落在碗脚边上的斑点，伸进碗脚里的那部分挪到外面，体积一点不丢。
void FloorFilm::addSplat(const StainSplat& s) {
    if (m_n == 0 || s.volume <= 0.0f) return;
    const double sa = std::max<double>(s.sigmaAlong, 1e-6), sc = std::max<double>(s.sigmaAcross, 1e-6);
    const double reach = kSplatExtent * std::max(sa, sc);
    const glm::dvec2 c(s.pos), d(s.dir);
    const auto toCell = [&](double x) { return static_cast<int>(std::floor((x + m_hw) / m_dx)); };
    const int i0 = std::max(0, toCell(c.x - reach)), i1 = std::min(m_n - 1, toCell(c.x + reach));
    const int j0 = std::max(0, toCell(c.y - reach)), j1 = std::min(m_n - 1, toCell(c.y + reach));
    double sum = 0.0;
    for (int pass = 0; pass < 2; ++pass) {
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                if (m_solid[idx(i, j)]) continue;
                const glm::dvec2 q((i + 0.5) * m_dx - m_hw - c.x, (j + 0.5) * m_dx - m_hw - c.y);
                const double a = glm::dot(q, d) / sa;
                const double b = (q.y * d.x - q.x * d.y) / sc;
                const double e2 = a * a + b * b;
                if (e2 > kSplatExtent * kSplatExtent) continue;
                const double w = std::exp(-0.5 * e2);
                if (pass == 0) {
                    sum += w;
                } else {
                    m_h[idx(i, j)] += s.volume * (w / sum) / (m_dx * m_dx);
                    markWet(i, j);
                }
            }
        if (pass == 0 && sum <= 0.0) break;
    }
    if (sum <= 0.0) {
        // 整块斑点都在障碍物上（或比一格还小）：放进离中心最近的空格子
        int best = -1;
        double bestD = 1e300;
        for (int j = 0; j < m_n; ++j)
            for (int i = 0; i < m_n; ++i) {
                if (m_solid[idx(i, j)]) continue;
                const double dx = (i + 0.5) * m_dx - m_hw - c.x, dz = (j + 0.5) * m_dx - m_hw - c.y;
                const double dd = dx * dx + dz * dz;
                if (dd < bestD) {
                    bestD = dd;
                    best = static_cast<int>(idx(i, j));
                }
            }
        if (best < 0) return;
        m_h[static_cast<size_t>(best)] += s.volume / (m_dx * m_dx);
        markWet(best % m_n, best / m_n);
    }
    m_moving = true;
    ++m_version;
}

void FloorFilm::step(const glm::dvec3& gEff, double dt, const FloorFilmParams& p) {
    m_lastSub = 0;
    if (m_n == 0 || m_i1 < m_i0 || dt <= 0.0) return;
    // 估计这一步要分几个小步：重力波速 √(g_n·h) 加上一步的最大流速，一个小步里最多走 cfl 格
    const double gn = std::max(-gEff.y, 0.0);
    double hMax = 0.0;
    for (int j = m_j0; j <= m_j1; ++j)
        for (int i = m_i0; i <= m_i1; ++i) hMax = std::max(hMax, m_h[idx(i, j)]);
    const double speed = std::sqrt(gn * hMax) + m_maxU;
    const int sub = std::clamp(static_cast<int>(std::ceil(dt * speed / (p.cfl * m_dx))), 1, std::max(p.maxSubsteps, 1));
    const double h = dt / sub;
    m_maxU = 0.0;
    for (int k = 0; k < sub; ++k) substep(gEff, h, p);
    m_lastSub = sub;

    // 平均流速（按体积加权）：格心的流量取两侧管道的平均
    double flux = 0.0, vol = 0.0;
    for (int j = m_j0; j <= m_j1; ++j)
        for (int i = m_i0; i <= m_i1; ++i) {
            const double qx = 0.5 * (m_qx[static_cast<size_t>(j) * (m_n + 1) + i] + m_qx[static_cast<size_t>(j) * (m_n + 1) + i + 1]);
            const double qz = 0.5 * (m_qz[idx(i, j)] + m_qz[static_cast<size_t>(j + 1) * m_n + i]);
            flux += std::sqrt(qx * qx + qz * qz);
            vol += m_h[idx(i, j)];
        }
    m_meanSpeed = vol > 0.0 ? flux / vol : 0.0;
    if (m_moving) ++m_version;
}

void FloorFilm::substep(const glm::dvec3& g, double dt, const FloorFilmParams& p) {
    const int n = m_n;
    const double gn = std::max(-g.y, 0.0);
    const double uCap = p.cfl * m_dx / dt;  // 流速上限：一个小步最多走 cfl 格（最后一道保险，正常情况下碰不到）
    // 处理的范围：有水的格子外扩一圈（外面的管道两头都没水，流量一定是 0）
    const int i0 = std::max(0, m_i0 - 1), i1 = std::min(n - 1, m_i1 + 1);
    const int j0 = std::max(0, m_j0 - 1), j1 = std::min(n - 1, m_j1 + 1);
    const double hPin = p.hPin, hAdv = std::max(p.hAdv, p.hPin), layerMax = std::max(p.layerMax, 1e-5);

    // 一根管道：A 在负方向一侧、B 在正方向一侧，gt 是等效重力沿管道方向的分量
    // 每根管道存的是**流速 u**，流量 q = u · h_f（h_f 取上游格能流的水深）。
    // 为什么不直接存 q：上游格快流干时 h_f → 0，存着的 q 不变就等于流速 q/h_f 变得无穷大，
    // 薄的一格会「顶着」压力差往厚的一格里灌（T025 实测：流速一直顶在上限、小步数居高不下）。存 u 就没有这个问题。
    const auto pipe = [&](double& u, double& q, size_t a, size_t b, double gt) {
        q = 0.0;
        // 两头都流不动（都不超过 h_pin：干的、或只剩一层薄膜）——湿痕的大部分面积都是这样，先跳过
        if (m_h[a] <= hPin + kMinFace && m_h[b] <= hPin + kMinFace) {
            u = 0.0;
            return;
        }
        if (m_solid[a] || m_solid[b]) {
            u = 0.0;
            return;
        }
        const double etaA = m_b[a] + m_h[a], etaB = m_b[b] + m_h[b];
        const double force = gn * (etaA - etaB) / m_dx + gt;  // 推着液体从 A 流向 B 的「加速度」
        // 管道里能流的水深 h_f（沿 fwd 方向流时）：
        //   两头都能流（都超过 h_pin）→ 取两头能流水深的平均（中心格式：上游格式在积水里会激起一格厚一格薄的棋盘振荡）
        //   只有上游能流 → 取上游的；往没湿过的格子爬还要上游 ≥ h_adv（前进门槛）
        const double mA = m_h[a] - hPin, mB = m_h[b] - hPin;  // 只有超过 h_pin 的部分能流（后退门槛）
        const auto faceDepth = [&](bool fwd) {
            const double mUp = fwd ? mA : mB, mDown = fwd ? mB : mA;
            const size_t up = fwd ? a : b, down = fwd ? b : a;
            if (mUp <= kMinFace) return 0.0;
            if (mDown > kMinFace) return 0.5 * (mUp + mDown);
            if (!m_wet[down] && m_h[up] < hAdv * m_advK[down]) return 0.0;  // 门槛看要爬上去的那一格的表面
            return mUp;
        };
        const bool fwd0 = u != 0.0 ? u > 0.0 : force > 0.0;  // 按现在的流向；静止时按受力方向
        const double hf0 = faceDepth(fwd0);
        if (hf0 <= kMinFace) {
            u = 0.0;
            return;
        }
        u += dt * force;
        // 层流薄膜的底摩擦 du/dt = −3ν·u/h_e²，隐式欧拉（无条件稳定、不会把速度减过零）
        const double he = std::min(hf0, layerMax);
        u /= 1.0 + 3.0 * p.nu * dt / (he * he);
        u = std::clamp(u, -uCap, uCap);
        // 这一小步里掉头了：按新方向重新看一次能流多深（新的上游可能流不动 → 这一小步不流）
        const double hf = (u > 0.0) == fwd0 ? hf0 : faceDepth(u > 0.0);
        q = u * hf;
        // 估计下一步的小步数只看「真有水在流」的管道（很薄的边靠限流保证不出负数）
        if (hf > hPin) m_maxU = std::max(m_maxU, std::abs(u));
    };

    // 1–3) 加速、摩擦、门槛
    // 只处理两头都在范围里的管道（范围只会变大，范围外的管道流量一直是 0；箱壁那一圈管道永远是 0）
    for (int j = j0; j <= j1; ++j)
        for (int i = i0 + 1; i <= i1; ++i)
            pipe(m_ux[static_cast<size_t>(j) * (n + 1) + i], m_qx[static_cast<size_t>(j) * (n + 1) + i], idx(i - 1, j),
                 idx(i, j), g.x);
    for (int j = j0 + 1; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i)
            pipe(m_uz[static_cast<size_t>(j) * n + i], m_qz[static_cast<size_t>(j) * n + i], idx(i, j - 1), idx(i, j), g.z);

    // 4) 限流：每格这一小步要流出的体积（÷Δx² 后是水深），超过它能流的部分（h − h_pin）就按比例缩小
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const double qxl = m_qx[static_cast<size_t>(j) * (n + 1) + i], qxr = m_qx[static_cast<size_t>(j) * (n + 1) + i + 1];
            const double qzl = m_qz[idx(i, j)], qzr = m_qz[static_cast<size_t>(j + 1) * n + i];
            const double out = (std::max(-qxl, 0.0) + std::max(qxr, 0.0) + std::max(-qzl, 0.0) + std::max(qzr, 0.0)) * dt / m_dx;
            const double avail = std::max(m_h[idx(i, j)] - hPin, 0.0);
            m_out[idx(i, j)] = out > avail ? (out > 0.0 ? avail / out : 0.0) : 1.0;
        }
    for (int j = j0; j <= j1; ++j)
        for (int i = i0 + 1; i <= i1; ++i) {
            const size_t f = static_cast<size_t>(j) * (n + 1) + i;
            if (m_qx[f] == 0.0) continue;
            const double s = m_out[m_qx[f] > 0.0 ? idx(i - 1, j) : idx(i, j)];
            m_qx[f] *= s;
            m_ux[f] *= s;  // 上游供不上：流速也跟着降，不会在干掉的格子边上越攒越快
        }
    for (int j = j0 + 1; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const size_t f = static_cast<size_t>(j) * n + i;
            if (m_qz[f] == 0.0) continue;
            const double s = m_out[m_qz[f] > 0.0 ? idx(i, j - 1) : idx(i, j)];
            m_qz[f] *= s;
            m_uz[f] *= s;
        }

    // 5) 搬水：一根管道的流量从一头减、另一头加，同一个数，体积守恒
    bool any = false;
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const double qxl = m_qx[static_cast<size_t>(j) * (n + 1) + i], qxr = m_qx[static_cast<size_t>(j) * (n + 1) + i + 1];
            const double qzl = m_qz[idx(i, j)], qzr = m_qz[static_cast<size_t>(j + 1) * n + i];
            const double net = qxl - qxr + qzl - qzr;
            if (net == 0.0) continue;
            any = true;
            m_h[idx(i, j)] += net * dt / m_dx;
            markWet(i, j);
        }
    m_moving = any;
}

double FloorFilm::volume() const {
    double s = 0.0;
    for (const double h : m_h) s += h;
    return s * m_dx * m_dx;
}

double FloorFilm::mobileVolume(const FloorFilmParams& p) const {
    double s = 0.0;
    for (const double h : m_h) s += std::max(h - p.hPin, 0.0);
    return s * m_dx * m_dx;
}

double FloorFilm::peak() const {
    double m = 0.0;
    for (const double h : m_h) m = std::max(m, h);
    return m;
}

glm::dvec2 FloorFilm::centroid() const {
    double s = 0.0;
    glm::dvec2 m(0.0);
    for (int j = 0; j < m_n; ++j)
        for (int i = 0; i < m_n; ++i) {
            const double h = m_h[idx(i, j)];
            s += h;
            m += h * glm::dvec2((i + 0.5) * m_dx - m_hw, (j + 0.5) * m_dx - m_hw);
        }
    return s > 0.0 ? m / s : glm::dvec2(0.0);
}


void FloorFilm::setSolid(const std::function<bool(double, double)>& solid) {
    if (m_n <= 0) return;
    for (int j = 0; j < m_n; ++j)
        for (int i = 0; i < m_n; ++i) {
            const bool s = solid && solid((i + 0.5) * m_dx - m_hw, (j + 0.5) * m_dx - m_hw);
            const size_t c = idx(i, j);
            m_solid[c] = s ? 1 : 0;
            if (s) m_h[c] = 0.0;
        }
    m_moving = true;
    ++m_version;
}

void FloorFilm::restoreFrom(const FloorFilm& snap) {
    const unsigned v = std::max(m_version, snap.m_version);
    *this = snap;
    m_version = v + 1;
    m_moving = true;
}

}  // namespace box
