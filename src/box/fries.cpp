#include "box/fries.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace box {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSubstepHz = 240.0;
constexpr double kMaxSpeed = 8.0;           // 速度上限 m/s：只防数值爆炸，正常到不了
constexpr double kMaxMargin = 0.03;         // 提前接触距离的上限 m
constexpr double kWakeSpeedFactor = 3.0;    // 醒着的薯条速度超过 sleepSpeed 的这么多倍，碰到谁就叫醒谁
constexpr double kFeatureMergeDist = 0.006; // 两个接触点离得这么近时只留一个 m
constexpr double kInteriorMinEps = 1e-5;    // 线段内部的最近点要比两端近这么多才算数 m

double sq(double x) { return x * x; }

// 叉乘矩阵意义下的「有效质量」分母：K = 1/ma + 1/mb + (ra×d)·Ia⁻¹(ra×d) + (rb×d)·Ib⁻¹(rb×d)
double effectiveMass(double invMa, double invMb, const glm::dmat3& invIa, const glm::dmat3& invIb, const glm::dvec3& ra,
                     const glm::dvec3& rb, const glm::dvec3& d) {
    const glm::dvec3 rna = glm::cross(ra, d), rnb = glm::cross(rb, d);
    const double k = invMa + invMb + glm::dot(rna, invIa * rna) + glm::dot(rnb, invIb * rnb);
    return k > 0.0 ? 1.0 / k : 0.0;
}

// 与法线垂直的两个切向：取法线分量最小的坐标轴做叉乘，结果只由法线决定（确定性）
void tangentBasis(const glm::dvec3& n, glm::dvec3& t1, glm::dvec3& t2) {
    const glm::dvec3 a = std::abs(n.x) <= std::abs(n.y) && std::abs(n.x) <= std::abs(n.z) ? glm::dvec3(1, 0, 0)
                         : std::abs(n.y) <= std::abs(n.z)                                  ? glm::dvec3(0, 1, 0)
                                                                                           : glm::dvec3(0, 0, 1);
    t1 = glm::normalize(glm::cross(n, a));
    t2 = glm::cross(n, t1);
}

// 黄金分割搜索：凸函数 f 在 [0,1] 上的最小值点。固定迭代次数，结果是确定的
template <class F>
double goldenMin(F f) {
    constexpr double kPhi = 0.6180339887498949;
    double a = 0.0, b = 1.0;
    double c = b - kPhi * (b - a), d = a + kPhi * (b - a);
    double fc = f(c), fd = f(d);
    for (int i = 0; i < 24; ++i) {
        if (fc < fd) {
            b = d;
            d = c;
            fd = fc;
            c = b - kPhi * (b - a);
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + kPhi * (b - a);
            fd = f(d);
        }
    }
    return 0.5 * (a + b);
}

uint64_t contactKey(int a, int b, int feature) {
    return (static_cast<uint64_t>(a) << 32) | (static_cast<uint64_t>(b) << 8) | static_cast<uint64_t>(feature);
}

}  // namespace

std::vector<FriesAabb> friesTrayPieces(const FriesLayout& l) {
    if (l.bucket) return {};  // T024：薯条桶不是几块板
    if (l.noTray) return {};  // T026：桶被拿走以后，也没有旧纸盒
    const double hx = 0.5 * l.trayWidth, hz = 0.5 * l.trayLength, t = l.trayWall;
    const double cx = l.trayCenterX, cz = l.trayCenterZ;
    const double y0 = l.floorY, yIn = y0 + t, yTop = yIn + l.trayHeight;
    std::vector<FriesAabb> v;
    v.push_back({{cx - hx - t, y0, cz - hz - t}, {cx + hx + t, yIn, cz + hz + t}});  // 盒底
    v.push_back({{cx - hx - t, y0, cz - hz - t}, {cx - hx, yTop, cz + hz + t}});     // 左壁
    v.push_back({{cx + hx, y0, cz - hz - t}, {cx + hx + t, yTop, cz + hz + t}});     // 右壁
    v.push_back({{cx - hx, y0, cz - hz - t}, {cx + hx, yTop, cz - hz}});             // 前壁
    v.push_back({{cx - hx, y0, cz + hz}, {cx + hx, yTop, cz + hz + t}});             // 后壁
    return v;
}

double dishDistance(const glm::dvec2& center, double floorY, const std::vector<glm::dvec2>& section, const glm::dvec3& p,
                    glm::dvec3& outPoint, glm::dvec3& outNormal) {
    // 三维点 → 剖面上的点 (ρ, h)：ρ = 离竖轴的水平距离，h = 离箱底的高度
    const glm::dvec2 rel(p.x - center.x, p.z - center.y);
    const double rho = glm::length(rel);
    const glm::dvec2 dir = rho > 1e-12 ? rel / rho : glm::dvec2(1.0, 0.0);
    const glm::dvec2 q(rho, p.y - floorY);
    // 最近的边（跳过轴上的那条：它是剖面的对称轴，不是盘子的表面）+ 穿越次数（全部边都算）
    double best = 1e30, sign = 1.0;
    glm::dvec2 bestPt = section.empty() ? q : section[0];
    const size_t n = section.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const glm::dvec2 a = section[i], e = section[j] - a, w = q - a;
        const bool onAxis = std::abs(a.x) < 1e-9 && std::abs(section[j].x) < 1e-9;
        if (!onAxis) {
            const double ee = glm::dot(e, e);
            const double t = ee > 0.0 ? std::clamp(glm::dot(w, e) / ee, 0.0, 1.0) : 0.0;
            const glm::dvec2 c = a + e * t;
            const double d2 = glm::dot(q - c, q - c);
            if (d2 < best) {
                best = d2;
                bestPt = c;
            }
        }
        // 水平射线穿越：这条边跨过 q 的高度、且 q 在边的某一侧
        const bool c1 = q.y >= a.y, c2 = q.y < section[j].y, c3 = e.x * w.y > e.y * w.x;
        if ((c1 && c2 && c3) || (!c1 && !c2 && !c3)) sign = -sign;
    }
    const double d = std::sqrt(best);
    glm::dvec2 n2;
    if (d > 1e-12) {
        n2 = (q - bestPt) / d * sign;  // 外面：从表面指向点；里面：反过来，仍是朝外
    } else {
        n2 = glm::dvec2(0.0, 1.0);  // 正好在表面上（几乎不会发生）：当作朝上，煎饺最常见的就是躺在盘面上
    }
    outPoint = {center.x + dir.x * bestPt.x, floorY + bestPt.y, center.y + dir.y * bestPt.x};
    outNormal = {dir.x * n2.x, n2.y, dir.y * n2.x};
    return sign * d;
}

void closestSegmentSegment(const glm::dvec3& p1, const glm::dvec3& q1, const glm::dvec3& p2, const glm::dvec3& q2,
                           double& s, double& t) {
    const glm::dvec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    const double a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
    constexpr double kEps = 1e-14;
    if (a <= kEps && e <= kEps) {
        s = t = 0.0;
        return;
    }
    if (a <= kEps) {
        s = 0.0;
        t = std::clamp(f / e, 0.0, 1.0);
        return;
    }
    const double c = glm::dot(d1, r);
    if (e <= kEps) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
        return;
    }
    const double b = glm::dot(d1, d2), denom = a * e - b * b;
    // 接近平行时 denom ≈ 0：先取 s = 0，下面再按 t 的范围修正
    s = denom > 1e-12 * a * e ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
    t = (b * s + f) / e;
    if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
    } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
    }
}

double signedDistanceAabb(const FriesAabb& box, const glm::dvec3& p, glm::dvec3& outPoint, glm::dvec3& outNormal) {
    const glm::dvec3 q = glm::clamp(p, box.min, box.max);
    const glm::dvec3 d = p - q;
    const double len2 = glm::dot(d, d);
    if (len2 > 0.0) {
        const double len = std::sqrt(len2);
        outPoint = q;
        outNormal = d / len;
        return len;
    }
    // 点在盒子里：从最近的面出去
    double best = p.x - box.min.x;
    glm::dvec3 n(-1, 0, 0);
    const auto consider = [&](double dist, const glm::dvec3& dir) {
        if (dist < best) {
            best = dist;
            n = dir;
        }
    };
    consider(box.max.x - p.x, {1, 0, 0});
    consider(p.y - box.min.y, {0, -1, 0});
    consider(box.max.y - p.y, {0, 1, 0});
    consider(p.z - box.min.z, {0, 0, -1});
    consider(box.max.z - p.z, {0, 0, 1});
    outPoint = p + n * best;
    outNormal = n;
    return -best;
}

double Fries::solidDistance(const Solid& s, const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const {
    switch (s.kind) {
        case Solid::kBox: return signedDistanceAabb(s.box, p, q, n);
        case Solid::kBucketWall: return m_layout.bucket->wallDistance(p, q, n);
        case Solid::kBucketBottom: return m_layout.bucket->bottomDistance(p, q, n);
        case Solid::kFrustum: return s.frustum.distance(p, q, n);
        case Solid::kDish:
            return dishDistance({m_layout.plate.cx, m_layout.plate.cz}, m_layout.plate.floorY, m_layout.plate.section, p, q, n);
        case Solid::kCylinder: break;
    }
    // 竖直的实心圆柱（碗，P5）
    const glm::dvec2 rel(p.x - s.cx, p.z - s.cz);
    const double rho = glm::length(rel);
    const glm::dvec2 dir = rho > 1e-12 ? rel / rho : glm::dvec2(1.0, 0.0);
    const double dr = rho - s.radius;
    const double dy = p.y > s.y1 ? p.y - s.y1 : (p.y < s.y0 ? p.y - s.y0 : 0.0);
    if (dr > 0.0 || dy != 0.0) {  // 在圆柱外面
        const double rq = std::min(rho, s.radius);
        q = {s.cx + dir.x * rq, std::clamp(p.y, s.y0, s.y1), s.cz + dir.y * rq};
        const glm::dvec3 d = p - q;
        const double len = glm::length(d);
        n = d / len;
        return len;
    }
    // 在圆柱里面：从最近的面出去
    const double toSide = -dr, toTop = s.y1 - p.y, toBottom = p.y - s.y0;
    if (toSide <= toTop && toSide <= toBottom) {
        n = {dir.x, 0.0, dir.y};
        q = p + n * toSide;
        return -toSide;
    }
    if (toTop <= toBottom) {
        n = {0.0, 1.0, 0.0};
        q = p + n * toTop;
        return -toTop;
    }
    n = {0.0, -1.0, 0.0};
    q = p + n * toBottom;
    return -toBottom;
}

glm::dmat3 Fries::worldInvInertia(const FriesBody& b) const {
    // 胶囊绕长轴对称：世界系 I⁻¹ = R·diag(1/Ix, 1/Iy, 1/Ix)·Rᵀ = (1/Ix)·E + (1/Iy − 1/Ix)·u·uᵀ，u 是长轴方向
    const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
    const double k = m_invIyy - m_invIxx;
    glm::dmat3 m(m_invIxx);
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) m[c][r] += k * u[c] * u[r];
    return m;
}

void Fries::reset(const FriesLayout& layout, const FriesParams& p) {
    m_layout = layout;
    m_radius = p.radius;
    m_halfLen = p.halfLength;
    m_mass = p.mass;

    // ---- 胶囊的转动惯量：圆柱 + 两个半球，按体积分配质量，绕质心 ----
    const double r = p.radius, h = 2.0 * p.halfLength;
    const double volCyl = kPi * r * r * h, volSph = 4.0 / 3.0 * kPi * r * r * r;
    const double mc = p.mass * volCyl / (volCyl + volSph), ms = p.mass - mc;
    const double iyy = mc * r * r / 2.0 + ms * 2.0 * r * r / 5.0;
    const double ixx = mc * (h * h / 12.0 + r * r / 4.0) + ms * (2.0 * r * r / 5.0 + h * h / 4.0 + 3.0 * h * r / 8.0);
    m_invIxx = 1.0 / ixx;
    m_invIyy = 1.0 / iyy;

    buildSolids();
    // ---- 在纸盒上方一层层撒下去（带种子的 PRNG，不用全局随机数）----
    std::mt19937 gen(static_cast<uint32_t>(p.seed));
    const auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(gen()) / 4294967296.0); };
    // 旧纸盒：count 根；薯条桶（T024 修订）：第 1 层 bucketStand 根 + 第 2 层（簇）bucketUpper 根 + 最上面斜插 looseCount 根
    const int total = layout.plate.on ? std::max(p.count, 0)
                      : layout.bucket ? std::max(p.bucketStand, 0) + std::max(p.bucketUpper, 0) + std::max(p.looseCount, 0)
                                      : std::max(p.count, 0);
    m_bodies.assign(static_cast<size_t>(total), FriesBody{});
    if (layout.plate.on) {
        placeOnPlate(p, gen);
    } else if (layout.bucket) {
        placeInBucket(p, gen);
    } else {
        const double spacing = 2.0 * r + 0.002;
        const int cols = std::max(1, static_cast<int>(std::floor(layout.trayWidth / spacing)));
        const double colWidth = layout.trayWidth / cols;
        const double zRange = std::max(0.0, 0.5 * layout.trayLength - p.halfLength - r - 0.002);
        const double yStart = layout.floorY + layout.trayWall + r + 0.002;
        for (int i = 0; i < p.count; ++i) {
            const int col = i % cols, layer = i / cols;
            FriesBody& b = m_bodies[static_cast<size_t>(i)];
            b.pos.x = layout.trayCenterX - 0.5 * layout.trayWidth + (col + 0.5) * colWidth + uniform(-0.0005, 0.0005);
            b.pos.y = yStart + layer * (2.0 * r + 0.004);
            b.pos.z = layout.trayCenterZ + uniform(-zRange, zRange);
            const double yaw = glm::radians(uniform(-3.0, 3.0)), pitch = glm::radians(uniform(-2.0, 2.0));
            // 本体长轴 +y → 世界 +z（顺着纸盒的长边），再加一点随机的偏转和俯仰
            b.rot = glm::angleAxis(yaw, glm::dvec3(0, 1, 0)) * glm::angleAxis(pitch, glm::dvec3(1, 0, 0)) *
                    glm::angleAxis(kPi / 2.0, glm::dvec3(1, 0, 0));
        }
    }
    // T012 修订 1：每根薯条的恢复系数、摩擦各乘 1 ± variation（另一个发生器，不改撒薯条的那串随机数）。
    // variation = 0 时两个倍数正好是 1.0，结果和以前逐位相同
    std::mt19937 vgen(static_cast<uint32_t>(p.seed) * 2654435761u + 1u);
    for (FriesBody& b : m_bodies) {
        const double u1 = static_cast<double>(vgen()) / 4294967296.0;
        const double u2 = static_cast<double>(vgen()) / 4294967296.0;
        b.eScale = 1.0 + p.variation * (2.0 * u1 - 1.0);
        b.muScale = 1.0 + p.variation * (2.0 * u2 - 1.0);
    }

    // ---- 静止重力下预先落定，开局画面是平静的 ----
    m_contacts.clear();
    m_cache.clear();
    m_refGeff = {0.0, -9.81, 0.0};
    const BoxInput still;
    const double h0 = 1.0 / kSubstepHz;
    for (int i = 0; i < static_cast<int>(std::lround(p.settleTime * kSubstepHz)); ++i) substep(still, p, h0);
    // T024 修订：斜插在最上面的那把，落定时偶尔有一两根顺着竖薯条的顶端滚过低口、掉到桶外
    // （竖薯条的顶比低口高 8 mm）。像店员装袋时撒在外面的不会放进去一样，把它们拿走，
    // 保证开局时「在桶里的 ÷ 总数」= 1。带种子、确定的；下标变了，接触缓存一起清掉
    if (layout.bucket || layout.plate.on) {  // T026：煎饺落定时滑出盘子的也拿走
        const size_t before = m_bodies.size();
        std::erase_if(m_bodies, [&](const FriesBody& b) { return !isInTray(b); });
        if (m_bodies.size() != before) {
            m_contacts.clear();
            m_cache.clear();
        }
    }
    m_prev = m_bodies;
}

void Fries::step(const BoxInput& in, const FriesParams& p, double dt) {
    m_prev = m_bodies;
    const int n = std::max(1, static_cast<int>(std::lround(dt * kSubstepHz)));
    const double h = dt / n;
    for (int i = 0; i < n; ++i) substep(in, p, h);
}

void Fries::collideSolid(int i, int solidIndex, const Solid& s, double margin) {
    const FriesBody& b = m_bodies[static_cast<size_t>(i)];
    glm::dvec3 q, n;
    // 粗检测：整根薯条的包围球碰不到就跳过
    if (solidDistance(s, b.pos, q, n) > m_halfLen + m_radius + margin) return;

    const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 p0 = b.pos - u * m_halfLen, p1 = b.pos + u * m_halfLen;
    const auto at = [&](double t) { return p0 + (p1 - p0) * t; };
    const auto add = [&](double t, int feature) {
        const glm::dvec3 p = at(t);
        const double d = solidDistance(s, p, q, n);
        const double sep = d - m_radius;
        if (sep >= margin) return;
        Contact c;
        c.a = i;
        c.b = -1;
        c.key = contactKey(i, static_cast<int>(m_bodies.size()) + solidIndex, feature);
        c.n = n;
        c.ra = p - n * m_radius - b.pos;
        c.sep = sep;
        m_contacts.push_back(c);
    };
    // 两个端点各查一次（平躺时有两个接触点，不会绕着一个点转），再加线段内部的最近点（比如搭在盒沿上）
    add(0.0, 0);
    add(1.0, 1);
    const double tMin = goldenMin([&](double t) {
        glm::dvec3 qq, nn;
        return solidDistance(s, at(t), qq, nn);
    });
    const double len = 2.0 * m_halfLen;
    if (tMin * len > kFeatureMergeDist && (1.0 - tMin) * len > kFeatureMergeDist) {
        glm::dvec3 qq, nn;
        const double dMid = solidDistance(s, at(tMin), qq, nn);
        const double d0 = solidDistance(s, p0, qq, nn), d1 = solidDistance(s, p1, qq, nn);
        if (dMid < std::min(d0, d1) - kInteriorMinEps) add(tMin, 2);
    }
}

void Fries::collidePair(int i, int j, double margin) {
    const FriesBody& a = m_bodies[static_cast<size_t>(i)];
    const FriesBody& b = m_bodies[static_cast<size_t>(j)];
    const double reach = 2.0 * (m_halfLen + m_radius) + margin;
    if (glm::dot(a.pos - b.pos, a.pos - b.pos) > reach * reach) return;

    const glm::dvec3 ua = a.rot * glm::dvec3(0.0, 1.0, 0.0), ub = b.rot * glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 a0 = a.pos - ua * m_halfLen, a1 = a.pos + ua * m_halfLen;
    const glm::dvec3 b0 = b.pos - ub * m_halfLen, b1 = b.pos + ub * m_halfLen;

    struct Candidate {
        glm::dvec3 pa, pb;
        int feature;
    };
    Candidate cand[5];
    int count = 0;
    const auto closestOn = [](const glm::dvec3& p, const glm::dvec3& s0, const glm::dvec3& s1) {
        const glm::dvec3 d = s1 - s0;
        const double t = std::clamp(glm::dot(p - s0, d) / glm::dot(d, d), 0.0, 1.0);
        return s0 + d * t;
    };
    const auto consider = [&](const glm::dvec3& pa, const glm::dvec3& pb, int feature) {
        if (glm::length(pa - pb) - 2.0 * m_radius < margin) cand[count++] = {pa, pb, feature};
    };
    // 四个端点：接近平行时靠它们给出两个分开的接触点
    consider(a0, closestOn(a0, b0, b1), 1);
    consider(a1, closestOn(a1, b0, b1), 2);
    consider(closestOn(b0, a0, a1), b0, 3);
    consider(closestOn(b1, a0, a1), b1, 4);
    // 真正的最近点：交叉放置时只有它。离某个端点接触很近时不重复添加
    double s = 0.0, t = 0.0;
    closestSegmentSegment(a0, a1, b0, b1, s, t);
    const glm::dvec3 pa = a0 + (a1 - a0) * s, pb = b0 + (b1 - b0) * t;
    bool merged = false;
    for (int k = 0; k < count; ++k)
        if (glm::length(cand[k].pa - pa) < kFeatureMergeDist) merged = true;
    if (!merged) consider(pa, pb, 0);
    if (count == 0) return;

    // 最多留两个：取相距最远的一对，足够挡住绕接触点的转动
    int keep0 = 0, keep1 = -1;
    double best = -1.0;
    for (int m = 0; m < count; ++m)
        for (int k = m + 1; k < count; ++k) {
            const double d = glm::length(cand[m].pa - cand[k].pa);
            if (d > best + 1e-12) {
                best = d;
                keep0 = m;
                keep1 = k;
            }
        }
    if (keep1 >= 0 && best < kFeatureMergeDist) keep1 = -1;  // 两个点几乎重合，留一个就够
    const auto add = [&](const Candidate& k) {
        glm::dvec3 d = k.pa - k.pb;
        const double len = glm::length(d);
        const glm::dvec3 n = len > 1e-9 ? d / len : glm::dvec3(0.0, 1.0, 0.0);
        Contact c;
        c.a = i;
        c.b = j;
        c.key = contactKey(i, j, k.feature);
        c.n = n;
        const glm::dvec3 mid = 0.5 * (k.pa + k.pb);
        c.ra = mid - a.pos;
        c.rb = mid - b.pos;
        c.sep = len - 2.0 * m_radius;
        m_contacts.push_back(c);
    };
    add(cand[keep0]);
    if (keep1 >= 0) add(cand[keep1]);
}

void Fries::collide(const FriesParams& p, double h) {
    m_contacts.clear();
    const int n = static_cast<int>(m_bodies.size());
    // 提前量随速度增大：这一步走得到的距离都要提前看到，否则快的薯条会穿过 3 mm 的纸板
    m_reach.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        const FriesBody& b = m_bodies[static_cast<size_t>(i)];
        m_reach[static_cast<size_t>(i)] = (glm::length(b.vel) + glm::length(b.angVel) * (m_halfLen + m_radius)) * h;
    }
    for (int i = 0; i < n; ++i) {
        if (m_bodies[static_cast<size_t>(i)].asleep) continue;
        const double margin = std::min(p.margin + m_reach[static_cast<size_t>(i)], kMaxMargin);
        for (int s = 0; s < static_cast<int>(m_solids.size()); ++s) collideSolid(i, s, m_solids[static_cast<size_t>(s)], margin);
    }
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) {
            if (m_bodies[static_cast<size_t>(i)].asleep && m_bodies[static_cast<size_t>(j)].asleep) continue;
            const double margin = std::min(p.margin + m_reach[static_cast<size_t>(i)] + m_reach[static_cast<size_t>(j)], kMaxMargin);
            collidePair(i, j, margin);
        }
}

void Fries::solve(const FriesParams& p, double h) {
    const size_t n = m_bodies.size();
    m_v.resize(n);
    m_w.resize(n);
    m_pv.assign(n, glm::dvec3(0.0));
    m_pw.assign(n, glm::dvec3(0.0));
    m_invM.resize(n);
    m_invI.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const FriesBody& b = m_bodies[i];
        m_v[i] = b.vel;
        m_w[i] = b.angVel;
        m_invM[i] = b.asleep ? 0.0 : 1.0 / m_mass;  // 睡着的薯条在这一步里当作静止不动的物体
        m_invI[i] = b.asleep ? glm::dmat3(0.0) : worldInvInertia(b);
    }
    static const glm::dmat3 kZero(0.0);

    const auto applyImpulse = [&](const Contact& c, const glm::dvec3& P) {
        const auto a = static_cast<size_t>(c.a);
        m_v[a] += m_invM[a] * P;
        m_w[a] += m_invI[a] * glm::cross(c.ra, P);
        if (c.b >= 0) {
            const auto b = static_cast<size_t>(c.b);
            m_v[b] -= m_invM[b] * P;
            m_w[b] -= m_invI[b] * glm::cross(c.rb, P);
        }
    };
    const auto applyAngular = [&](const Contact& c, const glm::dvec3& L) {
        m_w[static_cast<size_t>(c.a)] += m_invI[static_cast<size_t>(c.a)] * L;
        if (c.b >= 0) m_w[static_cast<size_t>(c.b)] -= m_invI[static_cast<size_t>(c.b)] * L;
    };
    const auto relVel = [&](const Contact& c) {
        const auto a = static_cast<size_t>(c.a);
        glm::dvec3 v = m_v[a] + glm::cross(m_w[a], c.ra);
        if (c.b >= 0) {
            const auto b = static_cast<size_t>(c.b);
            v -= m_v[b] + glm::cross(m_w[b], c.rb);
        }
        return v;
    };

    // 参与接触的薯条的总动能。序列冲量的迭代次数有限，没收敛时可能让动能略微上升，解完要检查
    m_inContact.assign(n, 0);
    for (const Contact& c : m_contacts) {
        m_inContact[static_cast<size_t>(c.a)] = 1;
        if (c.b >= 0) m_inContact[static_cast<size_t>(c.b)] = 1;
    }
    const auto contactEnergy = [&]() {
        double e = 0.0;
        for (size_t i = 0; i < n; ++i) {
            if (!m_inContact[i] || m_bodies[i].asleep) continue;
            const glm::dvec3 u = m_bodies[i].rot * glm::dvec3(0.0, 1.0, 0.0);
            const double wa = glm::dot(m_w[i], u);
            e += 0.5 * m_mass * glm::dot(m_v[i], m_v[i]) +
                 0.5 * (wa * wa / m_invIyy + (glm::dot(m_w[i], m_w[i]) - wa * wa) / m_invIxx);
        }
        return e;
    };
    const double energyBefore = contactEnergy();

    // ---- 准备：有效质量、法向目标速度、热启动 ----
    for (Contact& c : m_contacts) {
        const auto a = static_cast<size_t>(c.a);
        const double invMb = c.b >= 0 ? m_invM[static_cast<size_t>(c.b)] : 0.0;
        const glm::dmat3& invIb = c.b >= 0 ? m_invI[static_cast<size_t>(c.b)] : kZero;
        tangentBasis(c.n, c.t1, c.t2);
        c.massN = effectiveMass(m_invM[a], invMb, m_invI[a], invIb, c.ra, c.rb, c.n);
        c.massT1 = effectiveMass(m_invM[a], invMb, m_invI[a], invIb, c.ra, c.rb, c.t1);
        c.massT2 = effectiveMass(m_invM[a], invMb, m_invI[a], invIb, c.ra, c.rb, c.t2);
        const glm::dmat3 rollK = m_invI[a] + invIb;
        c.rollMass = glm::determinant(rollK) != 0.0 ? glm::inverse(rollK) : glm::dmat3(0.0);

        // 法向速度的下限。有间隙时允许这一步正好走完间隙（speculative contact）
        c.target = -std::max(c.sep, 0.0) / h;
        // 反弹：用**施加本步外力之前**的接近速度判断。否则箱子猛顶时 g_eff·dt 超过阈值，
        // 贴在盒底的薯条会被误判为撞击（见 T007 卡「颠飞机制 · 补充分析」）
        if (-c.vnPre > p.restThreshold && c.sep + c.vnPre * h <= 0.0) c.target = -p.restitution * pairScale(c, &FriesBody::eScale) * c.vnPre;

        // 热启动：沿用上一步同一接触的冲量。切向基每步会变，所以缓存世界系的切向冲量再投影
        const auto it = std::lower_bound(m_cache.begin(), m_cache.end(), c.key,
                                         [](const CachedImpulse& e, uint64_t k) { return e.key < k; });
        if (p.warmStart && it != m_cache.end() && it->key == c.key) {
            c.jn = it->jn;
            c.jt1 = glm::dot(it->jt, c.t1);
            c.jt2 = glm::dot(it->jt, c.t2);
            c.jr = it->jr;
            applyImpulse(c, c.n * c.jn + c.t1 * c.jt1 + c.t2 * c.jt2);
            applyAngular(c, c.jr);
        }
    }

    // ---- 速度迭代：滚动阻力 → 摩擦 → 法向（法向最后解，优先保证不穿透）----
    for (int it = 0; it < p.iterations; ++it) {
        for (Contact& c : m_contacts) {
            // 滚动阻力：力矩上限和法向力成正比
            if (p.rolling > 0.0) {
                glm::dvec3 wRel = m_w[static_cast<size_t>(c.a)];
                if (c.b >= 0) wRel -= m_w[static_cast<size_t>(c.b)];
                const glm::dvec3 old = c.jr;
                c.jr = old - c.rollMass * wRel;
                const double maxRoll = p.rolling * c.jn, len = glm::length(c.jr);
                if (len > maxRoll) c.jr *= len > 0.0 ? maxRoll / len : 0.0;
                applyAngular(c, c.jr - old);
            }
            // 摩擦：累积冲量夹在 ±μ·法向累积冲量之间（库仑摩擦）
            const double maxF = p.friction * pairScale(c, &FriesBody::muScale) * c.jn;
            const auto solveTangent = [&](const glm::dvec3& t, double mass, double& acc) {
                const double old = acc;
                acc = std::clamp(old - mass * glm::dot(relVel(c), t), -maxF, maxF);
                applyImpulse(c, t * (acc - old));
            };
            solveTangent(c.t1, c.massT1, c.jt1);
            solveTangent(c.t2, c.massT2, c.jt2);
            // 法向：累积冲量 ≥ 0（只能推不能拉）
            const double old = c.jn;
            c.jn = std::max(old - c.massN * (glm::dot(relVel(c), c.n) - c.target), 0.0);
            applyImpulse(c, c.n * (c.jn - old));
        }
    }

    // ---- 能量保护：碰撞只能消耗动能。解完比解之前多了，就把参与接触的薯条按比例缩回去（A2）----
    const double energyAfter = contactEnergy();
    if (energyAfter > energyBefore && energyAfter > 0.0) {
        const double scale = std::sqrt(energyBefore / energyAfter);
        for (size_t i = 0; i < n; ++i) {
            if (!m_inContact[i] || m_bodies[i].asleep) continue;
            m_v[i] *= scale;
            m_w[i] *= scale;
        }
    }

    // ---- 位置修正（split impulse）：伪速度只用来挪位置，用完就丢，不进真实速度，所以不会凭空加动能 ----
    for (int it = 0; it < p.iterations; ++it) {
        for (Contact& c : m_contacts) {
            const double pen = -c.sep - p.slop;
            if (pen <= 0.0) continue;
            const auto a = static_cast<size_t>(c.a);
            glm::dvec3 v = m_pv[a] + glm::cross(m_pw[a], c.ra);
            if (c.b >= 0) {
                const auto b = static_cast<size_t>(c.b);
                v -= m_pv[b] + glm::cross(m_pw[b], c.rb);
            }
            const double bias = std::min(p.baumgarte * pen / h, p.maxPush);
            const double old = c.jp;
            c.jp = std::max(old - c.massN * (glm::dot(v, c.n) - bias), 0.0);
            const glm::dvec3 P = c.n * (c.jp - old);
            m_pv[a] += m_invM[a] * P;
            m_pw[a] += m_invI[a] * glm::cross(c.ra, P);
            if (c.b >= 0) {
                const auto b = static_cast<size_t>(c.b);
                m_pv[b] -= m_invM[b] * P;
                m_pw[b] -= m_invI[b] * glm::cross(c.rb, P);
            }
        }
    }

    // ---- 记下这一步的冲量，下一步热启动用 ----
    m_cache.resize(m_contacts.size());
    for (size_t i = 0; i < m_contacts.size(); ++i) {
        const Contact& c = m_contacts[i];
        m_cache[i] = {c.key, c.jn, c.t1 * c.jt1 + c.t2 * c.jt2, c.jr};
    }
    std::sort(m_cache.begin(), m_cache.end(), [](const CachedImpulse& a, const CachedImpulse& b) { return a.key < b.key; });
}

void Fries::substep(const BoxInput& in, const FriesParams& p, double h) {
    const glm::dvec3 geff(in.effectiveGravity());
    const glm::dvec3 omega(in.angVel), alpha(in.angAccel);

    // ---- 外界变化大就全部叫醒 ----
    const bool rotating = glm::length(omega) > 0.1 || glm::length(alpha) > 0.5;
    if (glm::length(geff - m_refGeff) > p.wakeGeff || rotating) {
        m_refGeff = geff;
        for (FriesBody& b : m_bodies) {
            b.asleep = false;
            b.sleepTimer = 0.0;
        }
    }

    // ---- 碰撞检测（用施加外力之前的位置和速度）----
    collide(p, h);
    m_maxPenetration = 0.0;
    std::vector<char> touching(m_bodies.size(), 0);
    for (Contact& c : m_contacts) {
        FriesBody& a = m_bodies[static_cast<size_t>(c.a)];
        glm::dvec3 v = a.vel + glm::cross(a.angVel, c.ra);
        touching[static_cast<size_t>(c.a)] = 1;
        if (c.b >= 0) {
            FriesBody& b = m_bodies[static_cast<size_t>(c.b)];
            v -= b.vel + glm::cross(b.angVel, c.rb);
            touching[static_cast<size_t>(c.b)] = 1;
            // 醒着的薯条撞上睡着的薯条：把它叫醒
            const double wake = kWakeSpeedFactor * p.sleepSpeed;
            if (a.asleep && glm::length(b.vel) > wake) a.asleep = false, a.sleepTimer = 0.0;
            if (b.asleep && glm::length(a.vel) > wake) b.asleep = false, b.sleepTimer = 0.0;
        }
        c.vnPre = glm::dot(v, c.n);
        m_maxPenetration = std::max(m_maxPenetration, -c.sep);
    }

    // ---- 外力：等效重力 + 箱子转动带来的惯性力（P3）----
    //   欧拉力 −α×r、离心力 −ω×(ω×r)、科里奥利力 −2ω×v，r 是相对箱子中心的位置
    for (FriesBody& b : m_bodies) {
        if (b.asleep) continue;
        const glm::dvec3 a = geff - glm::cross(alpha, b.pos) - glm::cross(omega, glm::cross(omega, b.pos)) -
                             2.0 * glm::cross(omega, b.vel);
        b.vel += a * h;
    }

    solve(p, h);

    // ---- 积分位置和姿态（半隐式欧拉）----
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        FriesBody& b = m_bodies[i];
        if (b.asleep) continue;
        b.vel = m_v[i];
        b.angVel = m_w[i];
        const double speed = glm::length(b.vel);
        if (speed > kMaxSpeed) b.vel *= kMaxSpeed / speed;

        b.pos += (b.vel + m_pv[i]) * h;

        // 姿态：接触之外没有力矩，守恒的是角动量 L，不是角速度 ω。胶囊绕长轴对称（对称陀螺），有精确解：
        //   长轴 u 以角速率 |L|/Ix 绕 L 进动，同时本体以 (1/Iy − 1/Ix)(L·u) 绕 u 自转。
        // 如果直接让 ω 保持不变，转动惯量跟着姿态变，动能就会凭空增减（A2）
        const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
        const double Ix = 1.0 / m_invIxx, Iy = 1.0 / m_invIyy;
        const glm::dvec3 L = Ix * b.angVel + (Iy - Ix) * glm::dot(u, b.angVel) * u;
        const double Lmag = glm::length(L);
        if (Lmag > 1e-14) {
            const double k = m_invIyy - m_invIxx;
            const glm::dquat spin = glm::angleAxis(k * glm::dot(L, u) * h, u);
            const glm::dquat precess = glm::angleAxis(m_invIxx * Lmag * h, L / Lmag);
            b.rot = glm::normalize(precess * spin * b.rot);
            const glm::dvec3 u1 = b.rot * glm::dvec3(0.0, 1.0, 0.0);
            b.angVel = m_invIxx * L + k * glm::dot(L, u1) * u1;
        }
        // 位置修正的伪角速度只挪姿态，不进真实角速度。姿态变了转动惯量也变，转动动能不能因此变大（A2）
        const auto spinEnergy = [&]() {
            const glm::dvec3 axis = b.rot * glm::dvec3(0.0, 1.0, 0.0);
            const double wa = glm::dot(b.angVel, axis);
            return 0.5 * (wa * wa / m_invIyy + (glm::dot(b.angVel, b.angVel) - wa * wa) / m_invIxx);
        };
        const double spinBefore = spinEnergy();
        const glm::dvec3 pw = m_pw[i];
        b.rot = glm::normalize(b.rot + glm::dquat(0.0, pw.x, pw.y, pw.z) * b.rot * (0.5 * h));
        const double spinAfter = spinEnergy();
        if (spinAfter > spinBefore && spinAfter > 0.0) b.angVel *= std::sqrt(spinBefore / spinAfter);

        // ---- 休眠：贴着东西、速度持续很小 ----
        if (touching[i] && speed < p.sleepSpeed && glm::length(b.angVel) < p.sleepSpin) {
            b.sleepTimer += h;
            if (b.sleepTimer >= p.sleepTime) {
                b.asleep = true;
                b.vel = b.angVel = glm::dvec3(0.0);
            }
        } else {
            b.sleepTimer = 0.0;
        }
    }
}

void Fries::placeInBucket(const FriesParams& p, std::mt19937& gen) {
    const auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(gen()) / 4294967296.0); };
    const FryBucket& bk = *m_layout.bucket;
    const BucketParams& bp = bk.params();
    const double r = p.radius, hl = p.halfLength;
    const glm::dvec3 up(0.0, 1.0, 0.0);
    // ---- 六角格子（本体坐标 xz）：在高度 y 的内截面里，格点离内壁至少 r + 0.5 mm；(ox, oz) 是整体错开多少 ----
    const double spacing = 2.0 * r + 0.0008;
    const double rowDz = spacing * std::sqrt(3.0) / 2.0;
    const auto makeSlots = [&](double y, double ox, double oz) {
        std::vector<glm::dvec2> out;
        const double ext = 0.5 * std::max(bp.topW, bp.topD) + spacing;
        const int rows = static_cast<int>(std::ceil(ext / rowDz));
        const int cols = static_cast<int>(std::ceil(ext / spacing)) + 1;
        for (int row = -rows; row <= rows; ++row) {
            const double z = oz + row * rowDz;
            const double off = ox + ((row & 1) ? 0.5 * spacing : 0.0);
            for (int c = -cols; c <= cols; ++c) {
                const double x = off + c * spacing;
                const double rho = std::hypot(x, z), th = std::atan2(z, x);
                if (rho <= bk.radius(th, y) - bp.wall - r - 0.0005) out.push_back({x, z});
            }
        }
        return out;
    };
    const auto maxRhoOf = [](const std::vector<glm::dvec2>& s) {
        double m = 1e-6;
        for (const glm::dvec2& q : s) m = std::max(m, glm::length(q));
        return m;
    };
    // 轴线方向 d（单位向量）→ 姿态：先绕长轴随机转一下（只影响表面花纹朝哪），再把 +y 转到 d
    const auto orient = [&](const glm::dvec3& d) {
        const double spin = glm::radians(uniform(0.0, 360.0));
        const glm::dvec3 axis = glm::cross(up, d);
        const glm::dquat tilt = glm::length(axis) > 1e-9
                                    ? glm::angleAxis(std::acos(glm::clamp(d.y, -1.0, 1.0)), glm::normalize(axis))
                                    : glm::dquat(1.0, 0.0, 0.0, 0.0);
        return tilt * glm::angleAxis(spin, up);
    };
    const glm::dquat yaw = glm::angleAxis(glm::radians(bp.yawDeg), up);
    const auto put = [&](int i, const glm::dvec3& lowEnd, const glm::dvec3& d) {
        FriesBody& b = m_bodies[static_cast<size_t>(i)];
        b.pos = bk.toBox(lowEnd + hl * d);
        b.rot = glm::normalize(yaw * orient(d));
    };
    // 轴线（下端 a、方向 d）在桶沿以下的部分都在内壁里面吗（沿轴线取 9 个点查）
    const auto fitsWall = [&](const glm::dvec3& a, const glm::dvec3& d) {
        for (int k = 0; k <= 8; ++k) {
            const glm::dvec3 q = a + (2.0 * hl * k / 8.0) * d;
            const double th = std::atan2(q.z, q.x);
            if (q.y > bk.rimHeight(th)) continue;
            if (std::hypot(q.x, q.z) > bk.radius(th, q.y) - bp.wall - r - 0.0003) return false;
        }
        return true;
    };

    // ---- 第 1 层：桶底插满，竖着，按离中心的远近顺着桶壁的斜度往外张一点 ----
    const std::vector<glm::dvec2> slots0 = makeSlots(bp.wall, 0.0, 0.0);
    const double maxRho0 = maxRhoOf(slots0);
    const int n0 = std::min(p.bucketStand, static_cast<int>(slots0.size()));
    int idx = 0;
    double layerTop = bp.wall;  // 已放好的最高的下端以上 2(hl + r)（本体 y）
    for (; idx < n0; ++idx) {
        const glm::dvec2 s = slots0[static_cast<size_t>(idx)];
        const double rho = glm::length(s), th = std::atan2(s.y, s.x);
        const glm::dvec3 er = rho > 1e-9 ? glm::dvec3(s.x / rho, 0.0, s.y / rho) : glm::dvec3(1.0, 0.0, 0.0);
        const double flare = (bk.radius(th, bp.backH) - bk.radius(th, 0.0)) / bp.backH;
        const double tilt = std::atan(flare) * rho / maxRho0 + glm::radians(uniform(-0.5, 0.5));
        const glm::dvec3 d = std::cos(tilt) * up + std::sin(tilt) * er;
        const glm::dvec3 a(s.x, bp.wall + r + 0.0015, s.y);
        put(idx, a, d);
        layerTop = std::max(layerTop, a.y + 2.0 * hl * d.y + r);
    }

    // ---- 第 2 层（簇）：站在第 1 层的顶上，格子错开半格，下端落进下面三根顶端之间的窝里；
    // 越靠外张得越开（最外圈 fan_deg），上半截伸出桶沿、散成一簇。张开的角度受桶壁限制：
    // 桶沿以下的那段碰到内壁就一度一度往回收（人：「是那种簇状形态」）----
    const double y1 = layerTop + 0.0005;  // 第 2 层下端半球的最低点
    const std::vector<glm::dvec2> slots1 = makeSlots(y1 + r, 0.5 * spacing, rowDz / 3.0);
    const double maxRho1 = maxRhoOf(slots1);
    const int n1 = std::min(p.bucketUpper, static_cast<int>(slots1.size()));
    double clusterTop = layerTop;
    for (int k = 0; k < n1; ++k, ++idx) {
        const glm::dvec2 s = slots1[static_cast<size_t>(k)];
        const double rho = glm::length(s);
        const double az = std::atan2(s.y, s.x) + glm::radians(uniform(-8.0, 8.0));
        const glm::dvec3 er(std::cos(az), 0.0, std::sin(az));
        double tilt = glm::radians(p.fanDeg) * rho / maxRho1 + glm::radians(uniform(-1.5, 1.5));
        const glm::dvec3 a(s.x, y1 + r + uniform(0.0, 0.003), s.y);
        glm::dvec3 d = std::cos(tilt) * up + std::sin(tilt) * er;
        while (tilt > 0.0 && !fitsWall(a, d)) {
            tilt = std::max(0.0, tilt - glm::radians(1.0));
            d = std::cos(tilt) * up + std::sin(tilt) * er;
        }
        put(idx, a, d);
        clusterTop = std::max(clusterTop, a.y + 2.0 * hl * d.y + r);
    }

    // ---- 放不下的（bucketStand、bucketUpper 超过格子数）横搭在最上面，落定时自己找地方 ----
    const int extra = (p.bucketStand - n0) + (p.bucketUpper - n1);
    for (int k = 0; k < extra; ++k, ++idx) {
        const double ang = glm::radians(uniform(-25.0, 25.0));
        const glm::dvec3 d(std::cos(ang), 0.0, std::sin(ang));
        const glm::dvec3 a = glm::dvec3(uniform(-0.01, 0.01), clusterTop + r + 0.004 + k * (2.0 * r + 0.002),
                                        uniform(-0.006, 0.006)) - hl * d;
        put(idx, a, d);
    }
    const int nPlaced = idx;

    // ---- 上面再杂乱地插一把（looseCount 根）----
    // 真的薯条盒里，那一簇上面总还斜插着一把，它们最容易掉出来。做法：每根的下端放在簇的顶上
    // （留 1 mm，开局不重叠），倾斜 15°–40°，上端倒向桶沿高的那边（本体 +z）±50°；上端必须还在桶沿那一圈里，
    // 和已经放好的斜插薯条不能相交（两条轴线的最近距离 > 2r），不满足就重抽，挤不下就往上抬一层。
    // 之后的 2 s 预先落定里，它们顺着簇的顶端和桶壁滑、靠成一堆；滚到桶外的落定后拿走（见 reset）
    if (p.looseCount <= 0) return;
    const double baseY = clusterTop;
    std::vector<std::pair<glm::dvec3, glm::dvec3>> placed;  // 已放好的斜插薯条的轴线两端（本体坐标）
    for (int k = 0; k < p.looseCount; ++k) {
        glm::dvec3 a(0.0), d(0.0, 1.0, 0.0);
        double lift = 0.0;
        for (int tries = 0; tries < 240; ++tries) {
            if (tries > 0 && tries % 60 == 0) lift += 2.0 * r + 0.002;  // 这一层挤不下了，往上抬一层
            const double tilt = glm::radians(uniform(15.0, 40.0));
            const double az = glm::radians(90.0 + uniform(-50.0, 50.0));
            d = {std::sin(tilt) * std::cos(az), std::cos(tilt), std::sin(tilt) * std::sin(az)};
            const double th = glm::radians(uniform(10.0, 170.0)), s = 0.7 * std::sqrt(uniform(0.0, 1.0));
            const double yLow = baseY + r + 0.001 + lift;
            const double rr = s * (bk.radius(th, std::min(yLow, bp.backH)) - bp.wall - r);
            a = {rr * std::cos(th), yLow, rr * std::sin(th)};
            const glm::dvec3 q = a + 2.0 * hl * d;
            const double thq = std::atan2(q.z, q.x);
            if (std::hypot(q.x, q.z) > bk.radius(thq, std::min(q.y, bk.rimHeight(thq))) - bp.wall - r - 0.0005)
                continue;  // 上端出了桶
            bool clear = true;
            for (const auto& [p0, p1] : placed) {
                double s1 = 0.0, t1 = 0.0;
                closestSegmentSegment(a, q, p0, p1, s1, t1);
                if (glm::length((a + s1 * (q - a)) - (p0 + t1 * (p1 - p0))) < 2.0 * r + 0.0008) {
                    clear = false;
                    break;
                }
            }
            if (clear) break;  // 240 次都不行就用最后一次的（再往上抬过，落定时自己分开）
        }
        placed.emplace_back(a, a + 2.0 * hl * d);
        const double spin = glm::radians(uniform(0.0, 360.0));
        const glm::dquat rot = glm::angleAxis(std::acos(glm::clamp(d.y, -1.0, 1.0)), glm::normalize(glm::cross(up, d))) *
                               glm::angleAxis(spin, up);
        FriesBody& b = m_bodies[static_cast<size_t>(nPlaced + k)];
        b.pos = bk.toBox(a + hl * d);
        b.rot = glm::normalize(yaw * rot);
    }
}

// 静态碰撞体：箱子的六面（厚板）+ 纸盒的五块板 + 碗 + 桶 + 三个锥台（T026 从 reset 里提出来，setLayout 也用）
void Fries::buildSolids() {
    const FriesLayout& layout = m_layout;
    m_solids.clear();
    const double w = layout.boxHalfWidth, t = 0.05, y0 = layout.floorY, y1 = layout.ceilingY;
    const auto addBox = [&](const glm::dvec3& mn, const glm::dvec3& mx) {
        Solid s;
        s.box = {mn, mx};
        m_solids.push_back(s);
    };
    addBox({-w - t, y0 - t, -w - t}, {w + t, y0, w + t});  // 箱底
    addBox({-w - t, y1, -w - t}, {w + t, y1 + t, w + t});  // 箱顶
    addBox({-w - t, y0, -w - t}, {-w, y1, w + t});         // 左
    addBox({w, y0, -w - t}, {w + t, y1, w + t});           // 右
    addBox({-w, y0, -w - t}, {w, y1, -w});                 // 前
    addBox({-w, y0, w}, {w, y1, w + t});                   // 后
    for (const FriesAabb& a : friesTrayPieces(layout)) addBox(a.min, a.max);
    if (layout.hasBowl) {
        Solid s;
        s.kind = Solid::kCylinder;
        s.radius = layout.bowlRadius;
        s.y0 = layout.floorY;
        s.y1 = layout.bowlTopY;
        m_solids.push_back(s);
    }
    // T024：薯条桶的壁和底是两个碰撞体（薯条一头卡在墙角时两个面各给一个接触，和旧纸盒的 5 块板一样），
    // 再加上可乐杯、塑料盒、盘子三个锥台。旧布局时这里什么都不加，碰撞体的顺序和下标都和以前一样
    if (layout.bucket) {
        Solid s;
        s.kind = Solid::kBucketWall;
        m_solids.push_back(s);
        s.kind = Solid::kBucketBottom;
        m_solids.push_back(s);
    }
    for (const Frustum& f : layout.extraSolids) {
        Solid s;
        s.kind = Solid::kFrustum;
        s.frustum = f;
        m_solids.push_back(s);
    }
    if (layout.plate.on && layout.plate.section.size() >= 3) {  // T026：煎饺的盘子（真实剖面）
        Solid s;
        s.kind = Solid::kDish;
        m_solids.push_back(s);
    }
}

void Fries::setLayout(const FriesLayout& layout) {
    m_layout = layout;
    buildSolids();
    m_contacts.clear();
    m_cache.clear();
    for (FriesBody& b : m_bodies) {
        b.asleep = false;
        b.sleepTimer = 0.0;
    }
}

int Fries::removeHeld() {
    const size_t before = m_bodies.size();
    std::erase_if(m_bodies, [&](const FriesBody& b) { return isInTray(b); });
    const int removed = static_cast<int>(before - m_bodies.size());
    if (removed > 0) {
        m_contacts.clear();
        m_cache.clear();
        for (FriesBody& b : m_bodies) {
            b.asleep = false;
            b.sleepTimer = 0.0;
        }
    }
    m_prev = m_bodies;
    return removed;
}

// T026：煎饺摆在盘面上：底层 2 行 × 3 个（长轴沿 z，本体 +y → 世界 +z），上层 2 行 × 2 个居中交错叠放（最多 10 个两层，
// 再多继续往上叠）。加一点随机偏转，落定后像满满一盘刚出锅的锅贴
void Fries::placeOnPlate(const FriesParams& p, std::mt19937& gen) {
    const auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(gen()) / 4294967296.0); };
    const FriesLayout::Plate& pl = m_layout.plate;
    const double r = p.radius, len = 2.0 * (p.halfLength + p.radius);
    const double dx = 2.0 * r + 0.0055, dz = len + 0.004;
    for (size_t i = 0; i < m_bodies.size(); ++i) {
        FriesBody& b = m_bodies[i];
        const int idx = static_cast<int>(i);
        if (idx < 6) {
            const int col = idx % 3, row = idx / 3;
            b.pos.x = pl.cx + (col - 1) * dx + uniform(-0.001, 0.001);
            b.pos.z = pl.cz + (row - 0.5) * dz + uniform(-0.001, 0.001);
            b.pos.y = pl.topY + r + 0.001;
        } else {
            // 上层居中交错 2×2（每 4 个一层），稳稳架在底层煎饺之间
            const int k = (idx - 6) % 4, layer = 1 + (idx - 6) / 4;
            const int col = k % 2, row = k / 2;
            b.pos.x = pl.cx + (col - 0.5) * dx + uniform(-0.001, 0.001);
            b.pos.z = pl.cz + (row - 0.5) * (dz * 0.85) + uniform(-0.001, 0.001);
            b.pos.y = pl.topY + r + 0.001 + layer * (2.0 * r + 0.002);
        }
        const double yaw = glm::radians(uniform(-10.0, 10.0));
        b.rot = glm::angleAxis(yaw, glm::dvec3(0, 1, 0)) * glm::angleAxis(kPi / 2.0, glm::dvec3(1, 0, 0));
    }
}

bool Fries::isInTray(const FriesBody& b) const {
    if (m_layout.plate.on) {  // T026：煎饺在盘面上（掉到箱底的不算）
        const glm::dvec2 d(b.pos.x - m_layout.plate.cx, b.pos.z - m_layout.plate.cz);
        return glm::dot(d, d) < m_layout.plate.inner * m_layout.plate.inner && b.pos.y > m_layout.plate.topY - 0.005;
    }
    if (m_layout.bucket) return m_layout.bucket->inOutline(b.pos);
    return std::abs(b.pos.x - m_layout.trayCenterX) <= 0.5 * m_layout.trayWidth &&
           std::abs(b.pos.z - m_layout.trayCenterZ) <= 0.5 * m_layout.trayLength;
}

int Fries::inTrayCount() const {
    int n = 0;
    for (const FriesBody& b : m_bodies) n += isInTray(b) ? 1 : 0;
    return n;
}

double Fries::fraction() const {
    return m_bodies.empty() ? 1.0 : static_cast<double>(inTrayCount()) / static_cast<double>(m_bodies.size());
}

double Fries::topAboveTrayFloor() const {
    const std::vector<FriesAabb> tray = friesTrayPieces(m_layout);
    const double floorTop = m_layout.bucket ? m_layout.bucket->floorTopY() : tray.empty() ? m_layout.floorY : tray[0].max.y;
    double top = 0;
    for (const FriesBody& b : m_bodies) top = std::max(top, b.pos.y - floorTop);
    return top;
}

double Fries::verticalSpeedSpread() const {
    if (m_bodies.empty()) return 0.0;
    double mean = 0;
    for (const FriesBody& b : m_bodies) mean += b.vel.y;
    mean /= static_cast<double>(m_bodies.size());
    double var = 0;
    for (const FriesBody& b : m_bodies) var += (b.vel.y - mean) * (b.vel.y - mean);
    return std::sqrt(var / static_cast<double>(m_bodies.size()));
}

double Fries::kineticEnergy() const {
    double e = 0.0;
    for (const FriesBody& b : m_bodies) {
        e += 0.5 * m_mass * glm::dot(b.vel, b.vel);
        // 转动动能：ω 分解成沿长轴和垂直长轴两部分
        const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
        const double wa = glm::dot(b.angVel, u);
        const double wp2 = glm::dot(b.angVel, b.angVel) - sq(wa);
        e += 0.5 * (sq(wa) / m_invIyy + wp2 / m_invIxx);
    }
    return e;
}

int Fries::awakeCount() const {
    int n = 0;
    for (const FriesBody& b : m_bodies) n += b.asleep ? 0 : 1;
    return n;
}

}  // namespace box
