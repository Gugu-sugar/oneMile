#include "ride/road_surface.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "core/rng.h"

namespace ride {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kTypeShift = 28;  // 网格里的编码：类型 << 28 | 下标
enum : int { kTypeBump = 0, kTypeDip = 1, kTypeStep = 2 };

// 轮子弧线：离轮子最低点水平距离 s 处，轮子下沿比最低点高多少
double arc(double s, double r) { return r - std::sqrt(std::max(0.0, r * r - s * s)); }

// 直线 p + s·dir 落在矩形里的参数区间 [t0, t1]；不相交返回 false
bool lineRect(const glm::dvec2& p, const glm::dvec2& dir, const Rect2& r, double& t0, double& t1) {
    t0 = -std::numeric_limits<double>::infinity();
    t1 = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 2; ++k) {
        const double o = p[k], d = dir[k], lo = r.min[k], hi = r.max[k];
        if (std::abs(d) < 1e-12) {
            if (o < lo || o >= hi) return false;
            continue;
        }
        double a = (lo - o) / d, b = (hi - o) / d;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
    }
    return t0 < t1;
}

// 直线 p + s·dir 和圆 |x − c| = R 的两个交点参数；不相交返回 false
bool lineCircle(const glm::dvec2& p, const glm::dvec2& dir, const glm::dvec2& c, double R, double& t0, double& t1) {
    const glm::dvec2 m = p - c;
    const double b = glm::dot(m, dir);
    const double cc = glm::dot(m, m) - R * R;
    const double disc = b * b - cc;
    if (disc <= 0) return false;
    const double sq = std::sqrt(disc);
    t0 = -b - sq;
    t1 = -b + sq;
    return true;
}

bool inRect(const glm::dvec2& p, const Rect2& r) {
    // 半开区间：两个相邻矩形的公共边只算一边，不会把同一点算进两块
    return p.x >= r.min.x && p.x < r.max.x && p.y >= r.min.y && p.y < r.max.y;
}

}  // namespace

void RoadSurface::clear() {
    m_bumps.clear();
    m_dips.clear();
    m_steps.clear();
    m_cells.clear();
    m_nx = m_nz = 0;
}

void RoadSurface::finalize() {
    // 所有特征的包围盒 → 均匀网格。每个特征按自己的包围盒登记到覆盖的每一格
    glm::dvec2 mn(std::numeric_limits<double>::infinity()), mx(-std::numeric_limits<double>::infinity());
    auto grow = [&](const glm::dvec2& a, const glm::dvec2& b) {
        mn = glm::min(mn, a);
        mx = glm::max(mx, b);
    };
    std::vector<std::pair<Rect2, int>> items;
    for (size_t i = 0; i < m_bumps.size(); ++i) {
        const auto& b = m_bumps[i];
        const glm::dvec2 lo = glm::min(b.a, b.b) - b.width, hi = glm::max(b.a, b.b) + b.width;
        items.push_back({{lo, hi}, (kTypeBump << kTypeShift) | static_cast<int>(i)});
    }
    for (size_t i = 0; i < m_dips.size(); ++i) {
        const auto& d = m_dips[i];
        items.push_back({{d.center - d.radius, d.center + d.radius}, (kTypeDip << kTypeShift) | static_cast<int>(i)});
    }
    for (size_t i = 0; i < m_steps.size(); ++i)  // 台阶连同外圈的斜坡一起登记
        items.push_back({{m_steps[i].rect.min - m_bevel, m_steps[i].rect.max + m_bevel},
                         (kTypeStep << kTypeShift) | static_cast<int>(i)});
    for (const auto& it : items) grow(it.first.min, it.first.max);
    m_cells.clear();
    if (items.empty()) {
        m_nx = m_nz = 0;
        return;
    }
    m_gridMin = mn;
    m_nx = static_cast<int>(std::floor((mx.x - mn.x) / kCell)) + 1;
    m_nz = static_cast<int>(std::floor((mx.y - mn.y) / kCell)) + 1;
    m_cells.assign(static_cast<size_t>(m_nx) * m_nz, {});
    for (const auto& it : items) {
        const int x0 = std::clamp(static_cast<int>(std::floor((it.first.min.x - mn.x) / kCell)), 0, m_nx - 1);
        const int x1 = std::clamp(static_cast<int>(std::floor((it.first.max.x - mn.x) / kCell)), 0, m_nx - 1);
        const int z0 = std::clamp(static_cast<int>(std::floor((it.first.min.y - mn.y) / kCell)), 0, m_nz - 1);
        const int z1 = std::clamp(static_cast<int>(std::floor((it.first.max.y - mn.y) / kCell)), 0, m_nz - 1);
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x) m_cells[static_cast<size_t>(z) * m_nx + x].push_back(it.second);
    }
}

void RoadSurface::gather(const glm::dvec2& mn, const glm::dvec2& mx, std::vector<int>& bumps, std::vector<int>& dips,
                         std::vector<int>& steps) const {
    bumps.clear();
    dips.clear();
    steps.clear();
    if (m_nx == 0) return;
    const double fx0 = std::floor((mn.x - m_gridMin.x) / kCell), fx1 = std::floor((mx.x - m_gridMin.x) / kCell);
    const double fz0 = std::floor((mn.y - m_gridMin.y) / kCell), fz1 = std::floor((mx.y - m_gridMin.y) / kCell);
    if (fx1 < 0 || fz1 < 0 || fx0 > m_nx - 1 || fz0 > m_nz - 1) return;  // 完全在网格外面：没有任何特征
    const int x0 = std::max(0, static_cast<int>(fx0)), x1 = std::min(m_nx - 1, static_cast<int>(fx1));
    const int z0 = std::max(0, static_cast<int>(fz0)), z1 = std::min(m_nz - 1, static_cast<int>(fz1));
    for (int z = z0; z <= z1; ++z)
        for (int x = x0; x <= x1; ++x)
            for (int code : m_cells[static_cast<size_t>(z) * m_nx + x]) {
                const int type = code >> kTypeShift, id = code & ((1 << kTypeShift) - 1);
                (type == kTypeBump ? bumps : type == kTypeDip ? dips : steps).push_back(id);
            }
    // 一个特征可能登记在好几格里：去重，并排好序（求和的顺序固定，结果逐位可复现）
    for (auto* v : {&bumps, &dips, &steps}) {
        std::sort(v->begin(), v->end());
        v->erase(std::unique(v->begin(), v->end()), v->end());
    }
}

double RoadSurface::bumpPart(const glm::dvec2& p, const std::vector<int>& bumpIds) const {
    double h = 0;
    for (int i : bumpIds) {
        // 减速带：沿中线方向 u 落在 [0, L] 内，离中线的垂直距离 s 在 ±W/2 内时，h = H·½(1 + cos(2πs/W))。
        // 两端 s = ±W/2 处高度和斜率都是 0（余弦剖面是 C¹ 连续的），轮子压上去不会有折角
        const RoadBump& b = m_bumps[static_cast<size_t>(i)];
        const glm::dvec2 ab = b.b - b.a;
        const double L = glm::length(ab);
        if (L < 1e-9) continue;
        const glm::dvec2 u = ab / L, n(-u.y, u.x);
        const glm::dvec2 rel = p - b.a;
        const double along = glm::dot(rel, u);
        if (along < 0 || along > L) continue;
        const double s = glm::dot(rel, n);
        if (std::abs(s) > 0.5 * b.width) continue;
        // T014 端头斜坡：离两端 e = min(along, L − along) 不到 taper 时再乘 ½(1 − cos(π·e/taper))。
        // 端头处为 0、斜坡结束处为 1，两头的斜率都是 0，车轮从缺口边上蹭过时高度连续
        double endFactor = 1.0;
        if (b.taper > 0) {
            const double e = std::min(along, L - along);
            if (e < b.taper) endFactor = 0.5 * (1.0 - std::cos(kPi * e / b.taper));
        }
        h += endFactor * b.height * 0.5 * (1.0 + std::cos(2.0 * kPi * s / b.width));
    }
    return h;
}

double RoadSurface::stepPart(const glm::dvec2& p, const std::vector<int>& stepIds) const {
    // 台阶：矩形里面是顶面高度 top。T012 修订 1 起台阶外面有一圈斜坡（马路牙子的坡道，长 m_bevel）：
    // 离矩形 d 远处高 top·(1 − d/bevel)，到 d = bevel 落回 0。多块台阶重叠时取最高的，
    // 所以相邻的两块同高的人行道之间不会凹下去，矮台阶（0.15）旁边的高台阶（0.22）只在矮的上面多一段小坡
    double h = 0;
    for (int i : stepIds) {
        const RoadStep& s = m_steps[static_cast<size_t>(i)];
        if (inRect(p, s.rect)) {
            h = std::max(h, s.top);
        } else if (m_bevel > 0) {
            const double dx = std::max({s.rect.min.x - p.x, 0.0, p.x - s.rect.max.x});
            const double dz = std::max({s.rect.min.y - p.y, 0.0, p.y - s.rect.max.y});
            const double d = std::sqrt(dx * dx + dz * dz);
            if (d < m_bevel) h = std::max(h, s.top * (1.0 - d / m_bevel));
        }
    }
    return h;
}

double RoadSurface::dipPart(const glm::dvec2& p, const std::vector<int>& dipIds) const {
    // 坑洼和井盖：平底，边沿直上直下（T012 修订 1：坑洼原来是光滑的碗，轮子顺着坡下去又顺着坡上来，没有冲击；
    // 真实的坑狠在轮子撞上后沿的那一下）。轮子包络会把直边变成圆弧
    double h = 0;
    for (int i : dipIds) {
        const RoadDip& d = m_dips[static_cast<size_t>(i)];
        if (glm::length(p - d.center) < d.radius) h -= d.depth;
    }
    return h;
}

double RoadSurface::height(const glm::dvec2& p) const {
    std::vector<int> b, d, s;
    gather(p, p, b, d, s);
    return stepPart(p, s) + dipPart(p, d) + bumpPart(p, b);
}

double RoadSurface::contactHeight(const glm::dvec2& p, const glm::dvec2& dir, double r) const {
    // 求 g(s) = h(p + s·dir) − arc(s) 在 |s| ≤ r 上的最大值（轮子半径包络，tech-spec §5「悬挂」）。
    //
    // h 分成两部分：分段常数的（台阶顶面、坑洼、井盖）和连续变化的（减速带、台阶外圈的斜坡）。
    //   ① 先求出直线穿过台阶矩形（和它外圈斜坡）、坑和井盖圆的所有边界点，把 [−r, r] 切成若干小区间；
    //   ② 小区间里只有常数部分时，g = C − arc(s)，arc 在 s = 0 最小，所以最大值在区间里离 0 最近的点：解析解。
    //      台阶、坑的直边正好落在区间端点上，所以轮廓精确地是半径 r 的圆弧；
    //   ③ 有连续变化的部分时，在区间里均匀采 24 个点，取最大的那个，再在它两边用黄金分割法细化 30 次。
    // 取「所有区间的最大值」等于对闭区间取上确界：轮子顶在棱角上时，用的是高的那一侧。
    if (r <= 0) return height(p);
    const glm::dvec2 a = p - dir * r, b = p + dir * r;
    std::vector<int> bumpIds, dipIds, stepIds;
    gather(glm::min(a, b) - 0.01, glm::max(a, b) + 0.01, bumpIds, dipIds, stepIds);

    // 连续变化的部分沿这条线影响的参数范围（用来判断某个小区间里要不要采样）
    struct Range {
        double lo, hi;
    };
    std::vector<Range> smooth;

    // ① 边界点
    std::vector<double> br = {-r, r};
    auto push = [&](double t) {
        if (t > -r && t < r) br.push_back(t);
    };
    for (int i : stepIds) {
        const Rect2& rc = m_steps[static_cast<size_t>(i)].rect;
        double t0 = 0, t1 = 0, e0 = 0, e1 = 0;
        const bool hitIn = lineRect(p, dir, rc, t0, t1);
        if (hitIn) {
            push(t0);
            push(t1);
        }
        if (m_bevel > 0 && lineRect(p, dir, {rc.min - m_bevel, rc.max + m_bevel}, e0, e1)) {
            push(e0);
            push(e1);
            if (hitIn) {  // 斜坡在矩形两侧
                smooth.push_back({e0, t0});
                smooth.push_back({t1, e1});
            } else {  // 只擦过斜坡（比如斜着骑过台阶的角）
                smooth.push_back({e0, e1});
            }
        }
    }
    for (int i : dipIds) {
        const RoadDip& d = m_dips[static_cast<size_t>(i)];
        double t0, t1;
        if (lineCircle(p, dir, d.center, d.radius, t0, t1)) {
            push(t0);
            push(t1);
        }
    }
    std::sort(br.begin(), br.end());

    for (int i : bumpIds) {
        const RoadBump& bp = m_bumps[static_cast<size_t>(i)];
        const glm::dvec2 ab = bp.b - bp.a;
        const double L = glm::length(ab);
        if (L < 1e-9) continue;
        const glm::dvec2 u = ab / L, n(-u.y, u.x);
        const double s0 = glm::dot(p - bp.a, n), ds = glm::dot(dir, n);
        const double hw = 0.5 * bp.width;
        if (std::abs(ds) < 1e-12) {
            if (std::abs(s0) <= hw) smooth.push_back({-r, r});
            continue;
        }
        double t0 = (-hw - s0) / ds, t1 = (hw - s0) / ds;
        if (t0 > t1) std::swap(t0, t1);
        smooth.push_back({t0, t1});
    }

    double best = -std::numeric_limits<double>::infinity();
    for (size_t k = 0; k + 1 < br.size(); ++k) {
        const double lo = br[k], hi = br[k + 1];
        if (hi - lo < 1e-12) continue;
        // 坑和井盖在一个小区间里不变：在区间中点取值，端点上的归属不会因为舍入跳到另一边
        const glm::dvec2 mid = p + dir * (0.5 * (lo + hi));
        const double Cd = dipPart(mid, dipIds);
        const double s0 = std::clamp(0.0, lo, hi);
        bool hasSmooth = false;
        for (const Range& rg : smooth)
            if (rg.hi > lo && rg.lo < hi) hasSmooth = true;
        if (!hasSmooth) {
            best = std::max(best, Cd + stepPart(mid, stepIds) - arc(s0, r));  // ② 解析解
            continue;
        }
        // ③ 采样 + 黄金分割。台阶的值在离端点 1e-9 以内的地方取，免得半开区间的判断落到相邻的另一块上
        auto g = [&](double s) {
            const double sc = std::clamp(s, lo + 1e-9, hi - 1e-9);
            return Cd + stepPart(p + dir * sc, stepIds) + bumpPart(p + dir * s, bumpIds) - arc(s, r);
        };
        constexpr int kSamples = 24;
        int bestI = 0;
        double bestV = -std::numeric_limits<double>::infinity();
        for (int i = 0; i <= kSamples; ++i) {
            const double v = g(lo + (hi - lo) * i / kSamples);
            if (v > bestV) {
                bestV = v;
                bestI = i;
            }
        }
        double x0 = lo + (hi - lo) * std::max(0, bestI - 1) / kSamples;
        double x1 = lo + (hi - lo) * std::min(kSamples, bestI + 1) / kSamples;
        constexpr double kInvPhi = 0.6180339887498949;
        double c = x1 - kInvPhi * (x1 - x0), d = x0 + kInvPhi * (x1 - x0);
        double gc = g(c), gd = g(d);
        for (int it = 0; it < 30; ++it) {
            if (gc > gd) {
                x1 = d;
                d = c;
                gd = gc;
                c = x1 - kInvPhi * (x1 - x0);
                gc = g(c);
            } else {
                x0 = c;
                c = d;
                gc = gd;
                d = x0 + kInvPhi * (x1 - x0);
                gd = g(d);
            }
        }
        best = std::max({best, bestV, gc, gd, g(s0)});
    }
    return best;
}

RoadFeature RoadSurface::featureAt(const glm::dvec2& p, double r) const {
    std::vector<int> bumpIds, dipIds, stepIds;
    gather(p - r - 0.5, p + r + 0.5, bumpIds, dipIds, stepIds);
    for (int i : bumpIds) {
        const RoadBump& b = m_bumps[static_cast<size_t>(i)];
        const glm::dvec2 ab = b.b - b.a;
        const double L = glm::length(ab);
        if (L < 1e-9) continue;
        const glm::dvec2 u = ab / L, n(-u.y, u.x);
        const double along = glm::dot(p - b.a, u), s = glm::dot(p - b.a, n);
        if (along >= 0 && along <= L && std::abs(s) <= 0.5 * b.width + r) return RoadFeature::Bump;
    }
    for (int i : dipIds) {
        const RoadDip& d = m_dips[static_cast<size_t>(i)];
        if (glm::length(p - d.center) <= d.radius + r)
            return d.kind == RoadDip::Kind::Pothole ? RoadFeature::Pothole : RoadFeature::Manhole;
    }
    if (stepPart(p, stepIds) > 0) return RoadFeature::Step;  // 台阶顶上或斜坡上
    return RoadFeature::None;
}


RoadSurface buildCityRoad(const CityLayout& L, const RoadParams& P, std::uint64_t seed) {
    RoadSurface s;
    using K = CityArea::Kind;
    // 台阶：和 city 场景画出来的地面一致（D044）。街区地面被地块正好铺满，不另加
    for (const auto& a : L.areas) {
        if (a.kind == K::Sidewalk || a.kind == K::Lot) s.addStep({boundsOf(a.poly), P.curbTop});
        else if (a.kind == K::LotEmpty) s.addStep({boundsOf(a.poly), P.grassTop});
    }

    // 减速带、坑洼、井盖：另起一条随机数流（城市布局用的是默认流 54），楼房和道路不变。
    // 每次取随机数单独一句（求值顺序不确定，tech-spec §5「随机数与确定性」）
    core::Pcg32 rng(seed, 55);
    core::Pcg32 gapRng(seed, 56);  // T014：减速带的缺口（只在放了减速带时取数，不影响 rng 这条流）
    for (const auto& a : L.areas) {
        if (a.kind != K::RoadSegment) continue;
        const Rect2 r = boundsOf(a.poly);
        const glm::dvec2 size = r.size();
        const bool vertical = size.y > size.x;  // 沿 z 的路段
        // 局部坐标：along 沿路、lat 横穿路
        const double lo = vertical ? r.min.y : r.min.x, hi = vertical ? r.max.y : r.max.x;
        const double latLo = vertical ? r.min.x : r.min.y, latHi = vertical ? r.max.x : r.max.y;
        auto world = [&](double along, double lat) { return vertical ? glm::dvec2(lat, along) : glm::dvec2(along, lat); };
        const bool major = a.cls == RoadClass::Major;

        bool hasBump = false;
        double bumpAlong = 0;
        if (rng.chance(P.bumpProb)) {
            const bool fromHi = rng.below(2) == 1;
            const double dist = rng.range(P.bumpDistMin, P.bumpDistMax);
            const double c = fromHi ? hi - dist : lo + dist;
            if (c - 0.5 * P.bumpW >= lo + P.gap && c + 0.5 * P.bumpW <= hi - P.gap) {
                // T014（D057）：减速带不铺满，留出能安全通过的缺口。车行道分成一段（小路）或两段（大路，每个方向一段），
                // 每段用 gapRng 选缺口靠 s0 边、靠 s1 边，还是在中间（减速带分成两截）；缺口宽 bumpGapMin–bumpGapMax。
                // gapRng 是独立的随机数流，所以减速带沿路的位置、后面的坑洼和井盖都和 T012 一样
                auto addPiece = [&](double l0, double l1) {
                    if (l1 - l0 < 2.0 * P.bumpTaper + 0.2) return;  // 太短的一截不放（放了也只剩两个斜坡）
                    RoadBump b;
                    b.a = world(c, l0);
                    b.b = world(c, l1);
                    b.width = P.bumpW;
                    b.height = P.bumpH;
                    b.taper = P.bumpTaper;
                    s.addBump(b);
                };
                // 靠路缘的缺口要从马路牙子的斜坡（curbBevel，D053）外面算起，不然缺口里有一截是斜坡，平的部分不够宽。
                // curb0 / curb1：这一段的 s0 / s1 边是不是路缘（大路中间那条分界线不是）
                auto span = [&](double s0, double s1, bool curb0, bool curb1) {
                    const double in0 = curb0 ? P.curbBevel : 0.0, in1 = curb1 ? P.curbBevel : 0.0;
                    const double gapW = std::min(gapRng.range(P.bumpGapMin, std::max(P.bumpGapMin, P.bumpGapMax)), 0.5 * (s1 - s0));
                    const std::uint32_t where = gapRng.below(3);
                    if (where == 0) {
                        addPiece(s0 + in0 + gapW, s1);
                    } else if (where == 1) {
                        addPiece(s0, s1 - in1 - gapW);
                    } else {
                        constexpr double kMargin = 1.0;  // 中间的缺口离两边至少这么多，两截都不会太短
                        const double cLo = s0 + in0 + kMargin + 0.5 * gapW, cHi = s1 - in1 - kMargin - 0.5 * gapW;
                        const double gc = cHi > cLo ? gapRng.range(cLo, cHi) : 0.5 * (s0 + s1);
                        addPiece(s0, gc - 0.5 * gapW);
                        addPiece(gc + 0.5 * gapW, s1);
                    }
                };
                if (major) {
                    const double mid = 0.5 * (latLo + latHi);
                    span(latLo, mid, true, false);
                    span(mid, latHi, false, true);
                } else {
                    span(latLo, latHi, true, true);
                }
                hasBump = true;
                bumpAlong = c;
            }
        }

        struct Placed {
            double along, lat, radius;
        };
        std::vector<Placed> placed;
        auto tryPlace = [&](RoadDip::Kind kind, double R, double depth) {
            if (latHi - latLo < 2 * R || hi - lo < 2 * (R + P.gap)) return;
            for (int attempt = 0; attempt < 8; ++attempt) {
                const double along = rng.range(lo + P.gap + R, hi - P.gap - R);
                const double lat = rng.range(latLo + R, latHi - R);
                bool ok = !hasBump || std::abs(along - bumpAlong) >= 0.5 * P.bumpW + R + P.gap;
                for (const Placed& q : placed)
                    if (std::hypot(along - q.along, lat - q.lat) < R + q.radius + P.gap) ok = false;
                if (!ok) continue;
                RoadDip d;
                d.kind = kind;
                d.center = world(along, lat);
                d.radius = R;
                d.depth = depth;
                s.addDip(d);
                placed.push_back({along, lat, R});
                return;
            }
        };
        const int n = rng.intRange(0, major ? P.potholeMajorMax : P.potholeMinorMax);
        for (int k = 0; k < n; ++k) {
            const double R = rng.range(P.potholeRMin, P.potholeRMax);
            const double depth = rng.range(P.potholeDepthMin, P.potholeDepthMax);
            tryPlace(RoadDip::Kind::Pothole, R, depth);
        }
        if (major && rng.chance(P.manholeProb)) tryPlace(RoadDip::Kind::Manhole, P.manholeR, P.manholeDepth);
    }
    s.setCurbBevel(P.curbBevel);
    s.finalize();
    return s;
}

}  // namespace ride
