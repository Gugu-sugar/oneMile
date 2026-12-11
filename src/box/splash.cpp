#include "box/splash.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace box {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr uint64_t kSeed = 0x5EED5A1A5EED5A1Aull;  // 箱子没有关卡种子，用固定种子：同样的输入洒出同样的液滴
constexpr double kChildLift = 1e-6;                // 溅起的小液滴从箱底上方 1 µm 出发（正好在箱底上会被判成立刻落地）

bool insideTrayXZ(const SplashWorld& w, const glm::dvec3& p) {
    return w.hasTray && p.x > w.trayMin.x && p.x < w.trayMax.x && p.z > w.trayMin.z && p.z < w.trayMax.z;
}
bool insideTray(const SplashWorld& w, const glm::dvec3& p) {
    return insideTrayXZ(w, p) && p.y > w.trayMin.y && p.y < w.trayMax.y;
}

// 贴住一个面：挪回表面，去掉朝里的速度（和箱壁一样，之后顺着面往下滑）
void slideOff(SplashParticle& q, const glm::dvec3& n, double depth) {
    q.pos += n * depth;
    const double vn = glm::dot(q.vel, n);
    if (vn < 0.0) q.vel -= vn * n;
}

// 薯条桶：true = 落进桶里（被接住）。撞在外壁上的就地贴住
bool hitBucket(const FryBucket& b, const glm::dvec3& before, SplashParticle& q) {
    const glm::dvec3 c = b.toBox(glm::dvec3(0.0));
    if (std::hypot(q.pos.x - c.x, q.pos.z - c.z) > b.maxRadius() + 0.002 || q.pos.y > c.y + b.height() + 0.002)
        return false;  // 粗检测：离桶远
    glm::dvec3 n;
    const double d = b.outerDistance(q.pos, n);
    const glm::dvec3 L = b.toLocal(q.pos);
    if (d >= 0.0 || L.y >= b.rimHeight(std::atan2(L.z, L.x))) return false;
    // 进到外壁以内、桶沿以下：上一步在桶外侧（外壁外面、低于桶沿）→ 撞在外壁上；否则是从上面落进来的
    glm::dvec3 n0;
    const glm::dvec3 L0 = b.toLocal(before);
    const bool wasOutside = b.outerDistance(before, n0) >= 0.0 && L0.y < b.rimHeight(std::atan2(L0.z, L0.x));
    if (!wasOutside) return true;
    slideOff(q, n, -d);
    return false;
}

// T024：液滴和箱内容器（薯条桶、可乐杯、塑料盒、盘子）。before 是这一步开始时的位置。
// 返回 true = 被容器接住（落进桶里，或从上面落到盖子、盘子上），调用方把它记进「落进纸盒」那一项；
// 侧面撞上的就地贴住、往下滑，返回 false
bool hitContainers(const SplashWorld& w, const glm::dvec3& before, SplashParticle& q) {
    if (w.bucket && hitBucket(*w.bucket, before, q)) return true;
    for (const Frustum& f : w.solids) {
        if (!f.contains(q.pos)) continue;
        if (before.y >= f.y1) return true;  // 从顶上落下来：落在盖子 / 盘子上
        // 侧面：水平推回到这个高度的半径上
        const glm::dvec2 rel(q.pos.x - f.cx, q.pos.z - f.cz);
        const double rho = glm::length(rel);
        const glm::dvec2 er = rho > 1e-12 ? rel / rho : glm::dvec2(1.0, 0.0);
        slideOff(q, glm::dvec3(er.x, 0.0, er.y), f.radiusAt(q.pos.y) - rho);
    }
    return false;
}
}  // namespace

void Splash::reset() {
    m_parts.clear();
    m_index.clear();
    m_row = 0;
    m_tears = 0;
    m_sectors.fill(Sector{});
    m_rng = kSeed;
    m_spawned = 0;
    m_blobs = 0;
    m_lastDt = 0.0;
    m_peak = 0;
    m_emitted = m_landed = m_tray = m_fallback = 0.0;
}

double Splash::uniform() {
    // splitmix64（Steele 等，2014）：每次把状态加一个常数，再把 64 位打散。取高 53 位当 [0,1) 的小数
    uint64_t z = (m_rng += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return static_cast<double>(z >> 11) * (2.0 / 9007199254740992.0) - 1.0;  // 2^53
}

double Splash::airVolume() const {
    double v = 0.0;
    for (const SplashParticle& q : m_parts) v += q.volume;
    return v;
}

double Splash::pendingVolume() const {
    double v = 0.0;
    for (const Sector& s : m_sectors) v += s.credit;
    return v;
}

// 恒定加速度下的抛体：x(t) = x₀ + v₀t + ½gt²，v(t) = v₀ + gt。
// 一个物理步（1/120 s）里把 g_eff 当常量，这两个公式就是精确解；欧拉法（x += v·dt 再 v += g·dt）每步会差 ½g·dt²。
void Splash::ballistic(glm::dvec3& pos, glm::dvec3& vel, const glm::dvec3& g, double t) {
    pos += vel * t + 0.5 * g * (t * t);
    vel += g * t;
}

// 解 y₀ + v·t + ½g·t² = y_floor 的最小正根。记 a = ½g、b = v、c = y₀ − y_floor > 0：
//   a·t² + b·t + c = 0，  t = 2c / (−b + √(b² − 4ac))
// 这是求根公式分子分母同乘 (−b − √…) 得到的写法，c 很小（刚从箱底溅起）时也不会两个相近的数相减。
// g < 0（正常往下）时 b² − 4ac > b²，分母恒为正，一定有一个正根；g ≥ 0（失重或往上甩）时只有往下飞才落得到。
double Splash::timeToFloor(double y0, double vy, double gy, double yFloor, double tMax) {
    const double a = 0.5 * gy, b = vy, c = y0 - yFloor;
    if (c <= 0.0) return 0.0;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return -1.0;
    const double denom = -b + std::sqrt(disc);
    if (denom <= 1e-300) return -1.0;
    const double t = 2.0 * c / denom;
    return t <= tMax ? t : -1.0;
}

// 液团的体积在 [min, max] 里按对数均匀分布：V = min·(max/min)^s，s 在 [0,1) 均匀。
// 这样 0.3–0.6 mL 和 1–2 mL 的团一样多（各占一个「倍数区间」），小团个数多、大团个数少，
// 比在体积上均匀取（大团太多）更像真实泼出去的汤：真实液团的大小分布也是偏向小的、拖着一条长尾。
double Splash::blobVolume(const SplashParams& p) {
    const double lo = std::max(p.blobMin, 1e-12);
    const double hi = std::max(p.blobMax, lo);
    const double s = 0.5 * (uniform() + 1.0);
    return lo * std::pow(hi / lo, s);
}

// D_max / D₀ ≈ 0.9·We^¼（Clanet、Béguin、Richard、Quéré 2004，低粘度液滴撞上平板）。
// 例：1 mL 的团（D₀ = 12.4 mm）以 1.1 m/s 落地，σ = 0.05 N/m → We ≈ 300，D_max ≈ 3.7·D₀ ≈ 4.6 cm。
double Splash::spreadDiameter(double volume, double vDown, double surfaceTension) {
    if (volume <= 0.0) return 0.0;
    const double d0 = std::cbrt(6.0 * volume / kPi);  // V = π·D³/6
    const double we = kDensity * vDown * vDown * d0 / std::max(surfaceTension, 1e-6);
    return d0 * std::max(1.0, 0.9 * std::pow(we, 0.25));  // 慢慢放下的不会比自己还小
}

Splash::Fate Splash::advance(SplashParticle& q, const glm::dvec3& g, double t, const SplashWorld& w,
                             glm::dvec3& landPos, glm::dvec3& landVel) const {
    q.age += t;
    const glm::dvec3 before = q.pos;  // T024：判断从哪边撞上容器
    // ① 这一步里会不会落到箱底：会的话停在落地那一刻
    const double tf = timeToFloor(q.pos.y, q.vel.y, g.y, w.floorY, t);
    if (tf >= 0.0) {
        landPos = q.pos;
        landVel = q.vel;
        ballistic(landPos, landVel, g, tf);
        landPos.y = w.floorY;
        // 落点不能出箱子，也不能进碗脚（和 T008 的 Stain::landing 一样夹住）
        landPos.x = std::clamp(landPos.x, -w.halfWidth, w.halfWidth);
        landPos.z = std::clamp(landPos.z, -w.halfWidth, w.halfWidth);
        const double r = std::hypot(landPos.x, landPos.z);
        if (r < w.lipRadius && r > 1e-12) {
            landPos.x *= w.lipRadius / r;
            landPos.z *= w.lipRadius / r;
        }
        q.pos = landPos;
        q.vel = landVel;
        if (w.bucket) return w.bucket->inOutline(landPos) ? Fate::Tray : Fate::Landed;
        return insideTrayXZ(w, landPos) ? Fate::Tray : Fate::Landed;
    }
    // ② 没落地：飞完整个 t，再处理碰撞（一步最多飞 1 cm，比箱壁、纸盒都小得多，用「结束时在不在里面」判断就够）
    ballistic(q.pos, q.vel, g, t);
    // 四面箱壁：贴住，去掉朝外的速度，之后顺着壁往下落
    for (int axis : {0, 2}) {
        double& x = q.pos[axis];
        double& v = q.vel[axis];
        if (x > w.halfWidth) {
            x = w.halfWidth;
            v = std::min(v, 0.0);
        } else if (x < -w.halfWidth) {
            x = -w.halfWidth;
            v = std::max(v, 0.0);
        }
    }
    if (q.pos.y > w.topY) {  // 箱口：当作盖着（和薯条一样，P4）
        q.pos.y = w.topY;
        q.vel.y = std::min(q.vel.y, 0.0);
    }
    // 碗外壁：低于碗沿时不能进到碗沿外缘的半径里面。推回外缘，去掉朝里的速度（顺着外壁往下滑）
    const double r = std::hypot(q.pos.x, q.pos.z);
    if (q.pos.y < w.rimTopY && r < w.lipRadius && r > 1e-12) {
        const glm::dvec2 n(q.pos.x / r, q.pos.z / r);
        q.pos.x = n.x * w.lipRadius;
        q.pos.z = n.y * w.lipRadius;
        const double vn = q.vel.x * n.x + q.vel.z * n.y;
        if (vn < 0.0) {
            q.vel.x -= vn * n.x;
            q.vel.z -= vn * n.y;
        }
    }
    // T024：薯条桶和三个容器
    if (hitContainers(w, before, q)) {
        landPos = q.pos;
        landVel = q.vel;
        return Fate::Tray;
    }
    // 纸盒：进去就消失（F007：汤落进纸盒还没建模）
    if (insideTray(w, q.pos)) {
        landPos = q.pos;
        landVel = q.vel;
        return Fate::Tray;
    }
    return Fate::Flying;
}

void Splash::land(const SplashParticle& q, const glm::dvec3& landPos, const glm::dvec3& landVel,
                  const glm::dvec3& g, double tLeft, const SplashParams& p, const SplashWorld& w, Stain& stain,
                  const StainParams& sp, bool toStain, std::vector<SplashParticle>& born) {
    const glm::dvec2 pos(landPos.x, landPos.z), velH(landVel.x, landVel.z);
    const double vDown = -landVel.y;
    double keep = q.volume;
    // 二次飞溅：液团（第 0 代）砸得够快时，拿出一部分体积，往四周溅起一圈小液滴（只有一代）。
    // 颗数跟着团的体积走：大团溅得多，小团溅得少
    const int room = p.maxParticles - static_cast<int>(m_parts.size() + born.size());
    int n = 0;
    double crownVol = 0.0;
    if (q.generation == 0 && p.crownMax > 0 && vDown > p.crownSpeed && p.crownFraction > 0.0) {
        const double expected = p.crownFraction * q.volume / std::max(p.crownDrop, 1e-12);
        if (p.continuous) {
            // A+（D087）：采样点只有 0.027 mL，期望颗数常常不到 1。按期望值随机取整（0.3 → 30% 的概率溅 1 颗），
            // 每颗约 crownDrop：单个点溅起的体积有涨有落，但平均仍是 crownFraction，crown_drop_ml / crown_max 照样起作用。
            // 一颗最多拿走这个点的 kCrownTake，剩下的照常画湿痕
            constexpr double kCrownTake = 0.9;
            n = static_cast<int>(std::floor(expected));
            if (0.5 * (uniform() + 1.0) < expected - n) ++n;
            n = std::min({n, p.crownMax, room, 64});  // 64 = 下面权重数组的大小
            crownVol = std::min(n * p.crownDrop, kCrownTake * q.volume);
        } else {
            n = static_cast<int>(std::lround(expected));
            n = std::min({std::max(n, 1), p.crownMax, room});
            crownVol = q.volume * p.crownFraction;
        }
    }
    if (n > 0) {
        keep = q.volume - crownVol;
        // 每颗的体积随机（0.5–1.5 的权重再归一化），总和正好是 crownVol
        std::array<double, 64> wts{};
        n = std::min(n, static_cast<int>(wts.size()));
        double wsum = 0.0;
        for (int k = 0; k < n; ++k) wsum += (wts[k] = 1.0 + 0.5 * uniform());
        const double up = p.crownRestitution * vDown;  // 弹起的竖直速度
        const double base = kPi * uniform();           // 第一颗的方向随机，其余大致均匀分在一圈上
        for (int k = 0; k < n; ++k) {
            const double th = base + 2.0 * kPi * (k + 0.3 * uniform()) / n;
            SplashParticle c;
            c.generation = 1;
            c.volume = crownVol * wts[k] / wsum;
            c.seed = static_cast<float>(0.5 * (uniform() + 1.0));
            c.pos = glm::dvec3(landPos.x, w.floorY + kChildLift, landPos.z);
            c.prevPos = c.pos;
            // 水平：顺着原来的方向带走一半，再加上往四周散开的速度；竖直：往上弹
            // A+ 的两个比例走 tuning（splash.aplus_crown_spread / aplus_crown_up）：更斜、更往四周散，不再是竖直的一根根
            const double out = (p.continuous ? p.crownSpread : 0.5) * up * (0.7 + 0.3 * uniform());
            c.vel = glm::dvec3(0.5 * velH.x + out * std::cos(th), up * (p.continuous ? p.crownUp : 1.0) * (0.8 + 0.2 * uniform()),
                               0.5 * velH.y + out * std::sin(th));
            ++m_spawned;
            glm::dvec3 lp, lv;
            const Fate f = advance(c, g, tLeft, w, lp, lv);
            if (f == Fate::Flying) {
                born.push_back(c);
            } else if (f == Fate::Tray) {
                m_tray += c.volume;
            } else {
                m_landed += c.volume;
                if (toStain) stain.depositAt({lp.x, lp.z}, {lv.x, lv.z}, c.volume, sp);
            }
        }
    }
    m_landed += keep;
    if (toStain) {
        // 摊开：湿痕斑点的高斯半径取摊开直径的 1/4（半径 2σ 以内约占 86% 的汤），至少是 T008 的 σ
        StainParams spread = sp;
        spread.sigma = std::max(sp.sigma, 0.25 * spreadDiameter(q.volume, std::max(vDown, 0.0), p.surfaceTension));
        stain.depositAt(pos, velH, keep, spread);
    }
}

void Splash::step(const std::vector<SoupSwe::SpillEvent>& events, const glm::dvec3& gEff, double dt,
                  const SplashParams& p, const SplashWorld& w, Stain& stain, const StainParams& sp, bool toStain) {
    m_lastDt = dt;
    std::vector<SplashParticle> born;
    if (p.continuous) relaxVelocities(m_parts, p, dt);
    // ---- ① 推进已有的液团、液滴 ----
    size_t keepN = 0;
    for (size_t k = 0; k < m_parts.size(); ++k) {
        SplashParticle q = m_parts[k];
        q.prevPos = q.pos;
        const glm::dvec3 start = q.pos, startV = q.vel;
        glm::dvec3 lp, lv;
        const Fate f = advance(q, gEff, dt, w, lp, lv);
        if (f == Fate::Flying) {
            m_parts[keepN++] = q;
        } else if (f == Fate::Tray) {
            m_tray += q.volume;
        } else {
            // 落地后这一步还剩多少时间（溅起的小液滴要飞这么久）
            const double tf = timeToFloor(start.y, startV.y, gEff.y, w.floorY, dt);
            land(q, lp, lv, gEff, std::max(0.0, dt - tf), p, w, stain, sp, toStain, born);
        }
    }
    m_parts.resize(keepN);

    if (p.continuous) {
        // ---- A+（D087）：每条溢出事件就地拆成小采样点，不再攒进 32 个扇区；体积全部分配，SWE 不变 ----
        for (const auto& e : events) {
            if (e.volume <= 0.0) continue;
            m_emitted += e.volume;
            const double angle = std::atan2(e.pos.y, e.pos.x);
            const int requested = static_cast<int>(std::min(4096.0, std::ceil(e.volume / std::max(p.particleVolume, 1e-12))));
            const int room = std::max(0, p.maxParticles - static_cast<int>(m_parts.size() + born.size()));
            if (room == 0) {
                m_fallback += e.volume;
                if (toStain) stain.deposit(e, gEff, sp);
                continue;
            }
            const int n = std::min(std::max(requested, 1), room);
            for (int k = 0; k < n; ++k) {
                // 极端低碗沿时，前一个样本可能立即落地并生成二次液滴，占用原先预留的空间。
                if (static_cast<int>(m_parts.size() + born.size()) >= p.maxParticles) {
                    auto tail = e; tail.volume = e.volume * (n-k) / n;
                    m_fallback += tail.volume;
                    if (toStain) stain.deposit(tail, gEff, sp);
                    break;
                }
                // 位置：把这段弧分成 n 份，每个点落在自己那一份里的随机处（分层抽样：不扎堆、也不排成等距的一排）。
                // 出发时刻：在这一步里另外独立随机。旧版两者用同一个数（第 k 个点既在弧上第 k 份、又第 k 个出发），
                // 每一步出的点排成一条斜线，一步接一步就成了一道道规则的弧带
                const double phase = (k + 0.5 + 0.5 * uniform()) / n;
                const double a = angle + (phase - 0.5) * p.sourceWidth / std::max(w.lipRadius, 1e-6);
                const glm::dvec2 radial(std::cos(a), std::sin(a)), tangent(-radial.y, radial.x);
                SplashParticle q;
                q.volume = e.volume / n;
                q.seed = static_cast<float>(0.5 * (uniform() + 1.0));
                q.pos = glm::dvec3(w.lipRadius * radial.x, w.rimTopY, w.lipRadius * radial.y);
                q.prevPos = q.pos;
                const double j = p.sourceJitter;
                const glm::dvec2 vh = radial * (e.speed * (1.0 + j * uniform())) + tangent * (j * e.speed * uniform());
                const double vUp = p.sourceUp * (1.0 + j * uniform());
                q.vel = glm::dvec3(vh.x, vUp, vh.y);
                ++m_spawned;
                ++m_blobs;
                glm::dvec3 lp, lv;
                const double flyTime = dt * 0.5 * (uniform() + 1.0);
                const Fate f = advance(q, gEff, flyTime, w, lp, lv);
                if (f == Fate::Flying) born.push_back(q);
                else if (f == Fate::Tray) m_tray += q.volume;
                else {
                    const double tf = timeToFloor(q.prevPos.y, vUp, gEff.y, w.floorY, flyTime);
                    land(q, lp, lv, gEff, std::max(0.0, flyTime - tf), p, w, stain, sp, toStain, born);
                }
            }
        }
        m_parts.insert(m_parts.end(), born.begin(), born.end());
        reindex();
        ++m_row;
        m_peak = std::max(m_peak, static_cast<int>(m_parts.size()));
        return;
    }

    // ---- ② 这一步的溢出事件 → 按碗沿的扇区汇总 ----
    // 汤往往同时从一整段碗沿流出去：几十个网格管道各流一点点（常常不到 0.05 mL）。所以把碗沿分成 kSectors 个
    // 扇区，每个扇区攒一个「额度」：攒够这一团的体积（随机抽的）才出一团；这段碗沿不再流汤时，把零头一次放出去。
    std::array<SectorAcc, kSectors> acc{};
    for (const SoupSwe::SpillEvent& e : events) {
        if (e.volume <= 0.0) continue;
        m_emitted += e.volume;
        const double ang = std::atan2(e.pos.y, e.pos.x);  // −π..π
        const int s = std::clamp(static_cast<int>(std::floor((ang + kPi) / (2.0 * kPi) * kSectors)), 0, kSectors - 1);
        acc[s].volume += e.volume;
        acc[s].speedVol += e.speed * e.volume;  // 体积加权平均流速
        acc[s].posVol += e.pos * e.volume;      // 体积加权平均位置
    }

    // ---- ③ 每个扇区攒够了就出液团（按扇区编号的固定顺序：随机数的调用顺序固定，回放可复现）----
    const int maxN = std::max(1, p.maxPerEvent);
    std::array<double, 64> vols{};  // 这一步这个扇区要出的各团体积
    for (int s = 0; s < kSectors; ++s) {
        Sector& sec = m_sectors[s];
        const bool flowing = acc[s].volume > 0.0;
        if (flowing) {
            sec.credit += acc[s].volume;
            sec.speed = acc[s].speedVol / acc[s].volume;
            const double r = glm::length(acc[s].posVol);
            if (r > 1e-15) sec.dir = acc[s].posVol / r;
        }
        if (p.sheet) {  // 液膜（D086）：这一步流了汤的扇区各出一个膜上的点，不攒
            if (flowing) {
                emitSheet(s, sec.credit, p, w, gEff, dt, stain, sp, toStain, born);
                sec.credit = 0.0;
            }
            continue;
        }
        if (sec.credit <= kMinCredit) continue;  // 没有汤，或只剩浮点零头
        // 攒够一团出一团，每出一团再抽下一团的大小
        int n = 0;
        double vol = 0.0;  // 这次放出去的总体积
        const int cap = std::min(maxN, static_cast<int>(vols.size()));
        while (n < cap) {
            if (sec.target <= 0.0) sec.target = blobVolume(p);
            if (sec.credit - vol < sec.target * (1.0 - 1e-9)) break;
            vols[n++] = sec.target;
            vol += sec.target;
            sec.target = 0.0;
        }
        if (n == cap && sec.credit - vol > kMinCredit) {  // 洒得太猛：一步最多 cap 团，最后一团把额度全带走
            vols[n - 1] += sec.credit - vol;
            vol = sec.credit;
        }
        if (!flowing && sec.credit - vol > kMinCredit) {  // 这段碗沿停了：零头全部放出去（可能是一颗小的）
            if (n < cap)
                vols[n++] = sec.credit - vol;
            else
                vols[n - 1] += sec.credit - vol;
            vol = sec.credit;
            sec.target = 0.0;  // 下一股汤重新抽大小
        }
        if (n <= 0) continue;  // 还没攒够一团
        sec.credit = std::max(0.0, sec.credit - vol);
        // 流出方向取径向（和 T008 一样）：网格的管道只有 x、z 两个方向，用它会洒成十字形
        const glm::dvec2 radial = sec.dir;
        if (static_cast<int>(m_parts.size() + born.size()) + n > p.maxParticles) {
            // 粒子满了：按 T008 的解析平抛直接画湿痕，体积不丢
            m_fallback += vol;
            if (toStain) {  // toStain 为假时调用方已经按 T008 画过了
                SoupSwe::SpillEvent e;
                e.pos = radial * w.lipRadius;
                e.dir = radial;
                e.volume = vol;
                e.speed = sec.speed;
                stain.deposit(e, gEff, sp);
            }
            continue;
        }
        const glm::dvec2 tangent(-radial.y, radial.x);
        for (int i = 0; i < n; ++i) {
            SplashParticle q;
            q.volume = vols[i];
            q.seed = static_cast<float>(0.5 * (uniform() + 1.0));
            // 出发点：碗沿外缘、碗沿顶面的高度，沿碗沿切向随机错开一点
            const glm::dvec2 xz = radial * w.lipRadius + tangent * (p.posJitter * uniform());
            q.pos = glm::dvec3(xz.x, w.rimTopY, xz.y);
            q.prevPos = q.pos;
            const double speed = sec.speed * (1.0 + p.jitter * uniform());
            const double side = sec.speed * 0.5 * p.jitter * uniform();
            const double up = p.upSpeed * (0.75 + 0.25 * uniform());
            const glm::dvec2 vh = radial * speed + tangent * side;
            q.vel = glm::dvec3(vh.x, up, vh.y);
            ++m_spawned;
            ++m_blobs;
            // 这些汤是在这一步里陆续流出去的：出发时刻在这一步里随机，飞到这一步末尾
            const double delay = p.stagger ? 0.5 * (uniform() + 1.0) : 0.0;
            glm::dvec3 lp, lv;
            const Fate f = advance(q, gEff, (1.0 - delay) * dt, w, lp, lv);
            if (f == Fate::Flying) {
                born.push_back(q);
            } else if (f == Fate::Tray) {
                m_tray += q.volume;
            } else {
                m_landed += q.volume;  // 一步之内就落地（几乎不会发生）：不再溅
                if (toStain) stain.depositAt({lp.x, lp.z}, {lv.x, lv.z}, q.volume, sp);
            }
        }
    }
    m_parts.insert(m_parts.end(), born.begin(), born.end());
    // ---- ④ 液膜：拉太开的地方撕开，撕开处甩出小液滴 ----
    reindex();
    if (p.sheet) {
        std::vector<SplashParticle> fringe;
        tearSheet(p, fringe);
        m_parts.insert(m_parts.end(), fringe.begin(), fringe.end());
    }
    ++m_row;
    m_peak = std::max(m_peak, static_cast<int>(m_parts.size()));
}

// ======================= 液膜（D086） =======================
// 急刹时汤翻过碗沿是一整张薄膜（像浪头），不是一颗颗的。薄膜里的压力可以忽略（膜很薄，两面都是空气），
// 所以膜上每一小块都各自在等效重力下走抛物线：膜的样子 = 一堆抛体点 + 它们之间的连线。
// 每步每个流了汤的扇区出一个点；同一步、相邻扇区的点左右相连，同一扇区、相邻两步的点前后相连，
// 四个点围成一格、画两个三角形。膜往外飞时扇形张开、越拉越薄，连线拉长到 sheetTear 就撕开，
// 撕开的地方甩出几颗小液滴（浪花边上的碎沫）。点落地就和液团一样画湿痕、溅液滴，膜就这样一点点「倒」在箱底。

void Splash::emitSheet(int s, double volume, const SplashParams& p, const SplashWorld& w, const glm::dvec3& g,
                       double dt, Stain& stain, const StainParams& sp, bool toStain, std::vector<SplashParticle>& born) {
    const Sector& sec = m_sectors[s];
    const glm::dvec2 radial = sec.dir;
    if (static_cast<int>(m_parts.size() + born.size()) + 1 > p.maxParticles) {  // 满了：退回解析落点
        m_fallback += volume;
        if (toStain) {
            SoupSwe::SpillEvent e;
            e.pos = radial * w.lipRadius;
            e.dir = radial;
            e.volume = volume;
            e.speed = sec.speed;
            stain.deposit(e, g, sp);
        }
        return;
    }
    const glm::dvec2 tangent(-radial.y, radial.x);
    SplashParticle q;
    q.volume = volume;
    q.sector = s;
    q.row = m_row;
    q.links = 3;  // 先假定左右、前后都连着；邻居不存在时自然画不出三角形
    q.seed = static_cast<float>(0.5 * (uniform() + 1.0));
    const glm::dvec2 xz = radial * w.lipRadius;
    q.pos = glm::dvec3(xz.x, w.rimTopY, xz.y);
    q.prevPos = q.pos;
    const double speed = sec.speed * (1.0 + p.sheetJitter * uniform());
    const double side = sec.speed * 0.5 * p.sheetJitter * uniform();
    const double up = p.upSpeed * (0.9 + 0.1 * uniform());
    const glm::dvec2 vh = radial * speed + tangent * side;
    q.vel = glm::dvec3(vh.x, up, vh.y);
    ++m_spawned;
    ++m_blobs;
    // 一行膜在这一步里陆续流出去，按平均在半步时出发算（不像液团那样随机错开：那样膜会参差不齐）
    glm::dvec3 lp, lv;
    const Fate f = advance(q, g, 0.5 * dt, w, lp, lv);
    if (f == Fate::Flying) {
        born.push_back(q);
    } else if (f == Fate::Tray) {
        m_tray += q.volume;
    } else {
        m_landed += q.volume;
        if (toStain) stain.depositAt({lp.x, lp.z}, {lv.x, lv.z}, q.volume, sp);
    }
}

void Splash::reindex() {
    m_index.clear();
    for (int i = 0; i < static_cast<int>(m_parts.size()); ++i) {
        const SplashParticle& q = m_parts[i];
        if (q.sector >= 0) m_index[q.row * kSectors + q.sector] = i;
    }
}

int Splash::findSheet(int sector, long long row) const {
    const auto it = m_index.find(row * kSectors + ((sector % kSectors) + kSectors) % kSectors);
    return it == m_index.end() ? -1 : it->second;
}

// 膜的厚度 h ∝ 1 / 面积：一个点和它右边、下一行的邻居围成的小格，面积 ≈ |右连线|·|下连线|。
// 面积比刚连上时大了 sheetTear 倍（变薄到 1/sheetTear），这里就破：撕开拉得更长的那条线（一次一条，
// 所以膜会顺着拉得最狠的方向裂开，裂成一条条，而不是一下碎成一地）。缺一个邻居时按那条线自己的长度比算。
void Splash::tearSheet(const SplashParams& p, std::vector<SplashParticle>& born) {
    for (int i = 0; i < static_cast<int>(m_parts.size()); ++i) {
        SplashParticle& a = m_parts[i];
        if (a.sector < 0 || !(a.links & 3u)) continue;
        int nb[2] = {-1, -1};
        double stretch[2] = {1.0, 1.0}, len[2] = {0.0, 0.0};
        for (int bit = 0; bit < 2; ++bit) {
            if (!(a.links & (1u << bit))) continue;
            nb[bit] = bit == 0 ? findSheet(a.sector + 1, a.row) : findSheet(a.sector, a.row + 1);
            if (nb[bit] < 0) continue;  // 邻居还没出来或已经落地：这条线先不管
            const glm::dvec3 d = m_parts[nb[bit]].pos - a.pos;
            len[bit] = std::sqrt(glm::dot(d, d));
            float& rest = bit == 0 ? a.restRight : a.restDown;
            if (rest <= 0.0f) rest = static_cast<float>(std::max(len[bit], 1e-4));  // 第一次两点都在：记下原长
            stretch[bit] = len[bit] / rest;
        }
        const bool both = nb[0] >= 0 && nb[1] >= 0;
        const double thinning = both ? stretch[0] * stretch[1] : std::max(stretch[0], stretch[1]) *
                                                                    std::max(stretch[0], stretch[1]);
        if (thinning <= p.sheetTear) continue;
        const int bit = stretch[0] >= stretch[1] ? 0 : 1;
        if (nb[bit] < 0) continue;
        a.links &= static_cast<uint8_t>(~(1u << bit));  // 撕开，以后不再连上
        ++m_tears;
        // 撕开的边缘收成一道细丝，细丝断成几颗小液滴：两端各拿出 fringeFraction 的体积
        SplashParticle& b = m_parts[nb[bit]];
        const int n = std::min(p.fringeCount, p.maxParticles - static_cast<int>(m_parts.size() + born.size()));
        if (n <= 0 || p.fringeFraction <= 0.0) continue;
        const double va = a.volume * p.fringeFraction, vb = b.volume * p.fringeFraction;
        a.volume -= va;
        b.volume -= vb;
        const glm::dvec3 d = b.pos - a.pos;
        const glm::dvec3 mid = 0.5 * (a.pos + b.pos), vMid = 0.5 * (a.vel + b.vel);
        const glm::dvec3 dir = d / std::max(len[bit], 1e-9);
        for (int k = 0; k < n; ++k) {
            SplashParticle c;
            c.generation = 1;
            c.volume = (va + vb) / n;
            c.seed = static_cast<float>(0.5 * (uniform() + 1.0));
            // 沿撕开的方向错开，速度在两端之间再加一点乱
            const double t = n == 1 ? 0.0 : (k / (n - 1.0) - 0.5) * 0.6;
            c.pos = mid + d * t;
            c.prevPos = c.pos;
            const double spread = 0.15 * std::sqrt(glm::dot(vMid, vMid));
            c.vel = vMid + dir * (spread * uniform()) + glm::dvec3(0.0, spread * 0.5 * (uniform() + 1.0), 0.0);
            ++m_spawned;
            born.push_back(c);
        }
    }
}


void Splash::sheetTriangles(const SplashParams& p, std::vector<int>& tris) const {
    tris.clear();
    // 对角线 b-c：不超过 a 的两条连线刚连上时围成的格子对角线的 sheetTear 倍
    const auto near = [&](int a, int i, int j) {
        const SplashParticle& qa = m_parts[a];
        if (qa.restRight <= 0.0f || qa.restDown <= 0.0f) return true;
        const double lim = p.sheetTear * std::hypot(static_cast<double>(qa.restRight), static_cast<double>(qa.restDown));
        const glm::dvec3 d = m_parts[i].pos - m_parts[j].pos;
        return glm::dot(d, d) <= lim * lim;
    };
    // 格子 (s, k)、(s+1, k)、(s, k+1)、(s+1, k+1)：
    //   a ── b      三角形 a-b-c 要 a 的右、下两条线都在；三角形 b-d-c 要 b 的下、c 的右两条线都在；
    //   │  ╱ │      对角线 b-c 没有单独记撕没撕，拉太长就不画
    //   c ── d
    for (int a = 0; a < static_cast<int>(m_parts.size()); ++a) {
        const SplashParticle& qa = m_parts[a];
        if (qa.sector < 0) continue;
        const int b = findSheet(qa.sector + 1, qa.row);
        const int c = findSheet(qa.sector, qa.row + 1);
        if (b < 0 || c < 0 || !near(a, b, c)) continue;
        if ((qa.links & 3u) == 3u) {
            tris.push_back(a);
            tris.push_back(b);
            tris.push_back(c);
        }
        const int d = findSheet(qa.sector + 1, qa.row + 1);
        if (d >= 0 && (m_parts[b].links & 2u) && (m_parts[c].links & 1u)) {
            tris.push_back(b);
            tris.push_back(d);
            tris.push_back(c);
        }
    }
}

void Splash::emitExternal(const std::vector<ExternalEvent>& leaks, const glm::dvec3& gEff, double dt,
                          const SplashParams& p, const SplashWorld& w, Stain& stain, const StainParams& sp, bool toStain) {
    if (leaks.empty()) return;
    std::vector<SplashParticle> born;
    const double targetVol = std::max(p.continuous ? p.particleVolume : p.crownDrop, 1e-10);
    for (const ExternalEvent& e : leaks) {
        if (e.volume <= 0.0) continue;
        m_emitted += e.volume;
        const int requested = static_cast<int>(std::clamp(std::ceil(e.volume / targetVol), 1.0, 32.0));
        const int room = std::max(0, p.maxParticles - static_cast<int>(m_parts.size() + born.size()));
        if (room == 0) {
            m_fallback += e.volume;
            if (toStain) {
                const double lim = w.halfWidth - 0.005;
                const glm::dvec2 at = glm::clamp(glm::dvec2(e.pos.x, e.pos.z), glm::dvec2(-lim), glm::dvec2(lim));
                stain.depositAt(at, {e.vel.x, e.vel.z}, e.volume, sp);
            }
            continue;
        }
        const int n = std::min(requested, room);
        for (int k = 0; k < n; ++k) {
            SplashParticle q;
            q.generation = 2;  // 有盖容器漏出：不拉回碗沿、不二次溅射，落到箱底直接留湿痕
            q.volume = e.volume / n;
            q.seed = static_cast<float>(0.5 * (uniform() + 1.0));
            const glm::dvec3 jit(0.0015 * uniform(), 0.0005 * uniform(), 0.0015 * uniform());
            q.pos = e.pos + jit;
            q.prevPos = q.pos;
            q.vel = e.vel * (1.0 + 0.15 * uniform()) + glm::dvec3(0.03 * uniform(), 0.02 * uniform(), 0.03 * uniform());
            ++m_spawned;
            glm::dvec3 lp, lv;
            const double flyTime = dt * (0.25 + 0.5 * (uniform() + 1.0) * 0.75);
            const Fate f = advance(q, gEff, flyTime, w, lp, lv);
            if (f == Fate::Flying) {
                born.push_back(q);
            } else if (f == Fate::Tray) {
                // 漏液若意外碰到容器，沿出口方向退回箱底外沿记进湿痕，保持体积守恒且不凭空吞掉
                m_landed += q.volume;
                if (toStain) {
                    const double lim = w.halfWidth - 0.005;
                    const glm::dvec2 at = glm::clamp(glm::dvec2(e.pos.x, e.pos.z), glm::dvec2(-lim), glm::dvec2(lim));
                    stain.depositAt(at, {e.vel.x, e.vel.z}, q.volume, sp);
                }
            } else {
                const double tf = timeToFloor(q.prevPos.y, q.vel.y, gEff.y, w.floorY, flyTime);
                land(q, lp, lv, gEff, std::max(0.0, flyTime - tf), p, w, stain, sp, toStain, born);
            }
        }
    }
    if (!born.empty()) {
        m_parts.insert(m_parts.end(), born.begin(), born.end());
        m_peak = std::max(m_peak, static_cast<int>(m_parts.size()));
    }
}

}  // namespace box
