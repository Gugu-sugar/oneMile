#include "ride/clutter.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "core/rng.h"
#include "ride/city_gen.h"
#include "ride/road_surface.h"

namespace ride {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr std::uint64_t kStream = 59;  // 城市 54、路面事件 55、减速带缺口 56、灯 57、车 58
// 小路中间的组往哪边偏（D068）：另用一条流，每抽出一组固定取一个数。
// 主流 59 的取数一个没变，所以大路、路缘上的组和改之前一位不差
constexpr std::uint64_t kMidStream = 60;

// ---------- 一组杂物在「路段局部坐标」里的样子 ----------
// 局部坐标 (t, d)：t 沿路（从路段起点、即路口方块边量起），d 从路缘往路中间量（d < 0 在人行道上）。
// 局部到世界是保距变换（平移 + 旋转，可能带镜像），所以碰撞测试在局部坐标里做也一样
struct Proto {
    ClutterKind kind;
    double t, d;     // 中心
    double ang;      // 长边方向和「沿路」的夹角（往路中间转为正）
    double len, wid, height;
    double mass;
    std::uint8_t variant;
    bool isStatic;   // 路边摊
};

Obb2 localObb(const Proto& q) {
    Obb2 o;
    o.center = {q.t, q.d};
    o.u = {std::cos(q.ang), std::sin(q.ang)};
    o.v = {-o.u.y, o.u.x};
    o.halfU = q.len * 0.5;
    o.halfV = q.wid * 0.5;
    return o;
}

// 局部包围盒（按四个角算）
void extents(const Proto& q, double& t0, double& t1, double& d0, double& d1) {
    const Obb2 o = localObb(q);
    const glm::dvec2 eu = o.u * o.halfU, ev = o.v * o.halfV;
    const glm::dvec2 c[4] = {o.center + eu + ev, o.center + eu - ev, o.center - eu - ev, o.center - eu + ev};
    for (const auto& p : c) {
        t0 = std::min(t0, p.x);
        t1 = std::max(t1, p.x);
        d0 = std::min(d0, p.y);
        d1 = std::max(d1, p.y);
    }
}

// 一段路：路段面（两个路口方块之间的路面矩形）
struct Seg {
    glm::dvec2 c0{0.0};  // 中线上 t = 0 的点
    glm::dvec2 A{0.0};   // 沿路单位向量
    glm::dvec2 N{0.0};   // 横向单位向量（side = +1 那一侧的路缘方向）
    double len = 0, width = 0;
    RoadClass cls = RoadClass::Minor;
};

struct Placed {
    int seg, side;
    double t0, t1, dMax;
    bool middle;
};

double distPointRect(const glm::dvec2& p, const glm::dvec2& mn, const glm::dvec2& mx) {
    const glm::dvec2 q = glm::clamp(p, mn, mx);
    return glm::length(p - q);
}

}  // namespace

const char* clutterKindName(ClutterKind k) {
    static const char* kNames[kClutterKinds] = {"单车", "雪糕筒", "围挡", "路边摊", "塑料凳", "纸箱", "垃圾桶", "垃圾袋"};
    return kNames[static_cast<int>(k)];
}

ClutterShape clutterShape(ClutterKind k) {
    switch (k) {
        case ClutterKind::Bike: return {1.7, 0.6, 1.0};
        case ClutterKind::Cone: return {0.4, 0.4, 0.7};
        case ClutterKind::Barrier: return {2.0, 0.2, 1.0};
        case ClutterKind::Stall: return {2.0, 1.2, 2.2};
        case ClutterKind::Stool: return {0.4, 0.4, 0.45};
        case ClutterKind::Carton: return {0.6, 0.6, 0.5};
        case ClutterKind::Bin: return {0.6, 0.7, 1.0};
        case ClutterKind::Bag: return {0.5, 0.5, 0.4};
    }
    return {1.0, 1.0, 1.0};
}

ClutterLayout generateClutter(const CityLayout& city, const RoadSurface* road, const ClutterParams& p, std::uint64_t seed,
                              const std::vector<glm::dvec2>& spots, const glm::dvec2& spawn) {
    ClutterLayout out;
    if (!p.enabled) return out;
    core::Pcg32 rng(seed, kStream);
    core::Pcg32 midRng(seed, kMidStream);

    // 路段：城市的「面」里的 RoadSegment（已经不含路口方块）
    std::vector<Seg> segs;
    for (const auto& a : city.areas) {
        if (a.kind != CityArea::Kind::RoadSegment) continue;
        const Rect2 r = boundsOf(a.poly);
        const glm::dvec2 s = r.size(), c = r.center();
        Seg g;
        g.cls = a.cls;
        if (s.y > s.x) {  // 沿 z
            g.A = {0.0, 1.0};
            g.N = {1.0, 0.0};
            g.len = s.y;
            g.width = s.x;
            g.c0 = {c.x, r.min.y};
        } else {
            g.A = {1.0, 0.0};
            g.N = {0.0, 1.0};
            g.len = s.x;
            g.width = s.y;
            g.c0 = {r.min.x, c.y};
        }
        segs.push_back(g);
    }

    const double sumW = p.groupWeight[0] + p.groupWeight[1] + p.groupWeight[2] + p.groupWeight[3] + p.groupWeight[4];
    const ClutterShape bike = clutterShape(ClutterKind::Bike), cone = clutterShape(ClutterKind::Cone),
                       barrier = clutterShape(ClutterKind::Barrier), stall = clutterShape(ClutterKind::Stall),
                       stool = clutterShape(ClutterKind::Stool), cartonMax = clutterShape(ClutterKind::Carton),
                       bin = clutterShape(ClutterKind::Bin), bag = clutterShape(ClutterKind::Bag);
    const double cartonVMin = 0.3 * 0.3 * 0.25, cartonVMax = cartonMax.len * cartonMax.wid * cartonMax.height;
    auto mk = [&](ClutterKind k, double t, double d, double ang, const ClutterShape& sh, std::uint8_t var) {
        return Proto{k, t, d, ang, sh.len, sh.wid, sh.height, p.mass[static_cast<int>(k)], var, k == ClutterKind::Stall};
    };

    std::vector<Placed> placed;
    int groupId = 0;
    for (size_t si = 0; si < segs.size(); ++si) {
        const Seg& g = segs[si];
        const double mean = g.cls == RoadClass::Major ? p.majorGroups : p.minorGroups;
        const int maxGroups = static_cast<int>(std::ceil(mean - 1e-9));
        const double pInc = maxGroups > 0 ? mean / maxGroups : 0.0;
        for (int gi = 0; gi < maxGroups; ++gi) {
            if (!rng.chance(pInc)) continue;
            ++out.groupsTried;
            // ===== ① 抽数：这一组要用的随机数全部在这里抽完 =====
            const int side = rng.chance(0.5) ? 1 : -1;
            double pick = rng.uniform() * sumW;
            int type = 0;
            while (type < kClutterGroups - 1 && pick >= p.groupWeight[static_cast<size_t>(type)]) {
                pick -= p.groupWeight[static_cast<size_t>(type)];
                ++type;
            }
            const double uPos = rng.uniform();
            const double uMid = midRng.uniform();  // 不管放不放中间都取，见 kMidStream
            const auto grp = static_cast<ClutterGroup>(type);
            const bool middle = p.minorMiddle && g.cls == RoadClass::Minor &&
                                (grp == ClutterGroup::Bikes || grp == ClutterGroup::Works || grp == ClutterGroup::Cartons);
            std::vector<Proto> q;
            switch (static_cast<ClutterGroup>(type)) {
                case ClutterGroup::Bikes: {
                    // 一排单车：斜停在路缘，车头伸进路面 0.5–1.2 m，车尾在人行道上
                    const int n = rng.intRange(p.bikeMin, std::max(p.bikeMin, p.bikeMax));
                    const double theta = rng.range(60.0, 90.0) * kDeg;
                    const bool mirror = rng.chance(0.5);
                    const double protrude = rng.range(0.5, 1.2);
                    for (int i = 0; i < n; ++i) {
                        const double jitter = rng.range(-15.0, 15.0) * kDeg;
                        const auto var = static_cast<std::uint8_t>(rng.below(4));
                        const double a = (mirror ? kPi - theta : theta) + jitter;
                        const double dC = protrude - bike.len * 0.5 * std::sin(a);
                        q.push_back(mk(ClutterKind::Bike, 0.5 + i * 0.75, dC, a, bike, var));
                    }
                    break;
                }
                case ClutterGroup::Works: {
                    // 施工区：围挡围成贴着路缘的长方形，一头摆雪糕筒斜着收窄
                    const double L = rng.range(6.0, 10.0), W = rng.range(1.5, 2.5);
                    const int nCones = rng.intRange(2, 4);
                    const bool conesAfter = rng.chance(0.5);
                    const int k = std::max(2, static_cast<int>(std::lround((L - 0.4) / 2.05)));
                    const double Leff = k * 2.05 + 0.4;
                    const double off = conesAfter ? 0.0 : 1.2 * nCones + 0.4;  // 雪糕筒在前头时整组往后挪
                    for (int i = 0; i < k; ++i)
                        q.push_back(mk(ClutterKind::Barrier, off + 0.2 + 1.025 + i * 2.05, W - 0.1, 0.0, barrier, 0));
                    // 摆在小路中间时没有路缘挡着外侧，外侧也补一排围挡（不取随机数）。
                    // 放在两头那两块横围挡（d 从 W−2.25 到 W−0.25）外面，留 5 cm，组内防重叠那一步不会把它们推开
                    if (middle)
                        for (int i = 0; i < k; ++i)
                            q.push_back(mk(ClutterKind::Barrier, off + 0.2 + 1.025 + i * 2.05, W - 2.4, 0.0, barrier, 0));
                    q.push_back(mk(ClutterKind::Barrier, off + 0.1, W - 1.25, kPi * 0.5, barrier, 0));
                    q.push_back(mk(ClutterKind::Barrier, off + Leff - 0.1, W - 1.25, kPi * 0.5, barrier, 0));
                    for (int i = 0; i < nCones; ++i) {
                        const double t = conesAfter ? off + Leff + 1.2 * (i + 1) : off - 1.2 * (i + 1);
                        const double d = std::max(0.3, W * (1.0 - (i + 1.0) / (nCones + 1.0)));
                        q.push_back(mk(ClutterKind::Cone, t, d, 0.0, cone, 0));
                    }
                    break;
                }
                case ClutterGroup::Stall: {
                    // 路边摊：后半在人行道上，前面伸进路面；旁边散放塑料凳和纸箱
                    const double protrude = rng.range(0.5, 1.0);
                    const auto var = static_cast<std::uint8_t>(rng.below(6));
                    const int nStools = rng.intRange(2, 4);
                    int slots[4] = {0, 1, 2, 3};
                    for (int i = 3; i > 0; --i) std::swap(slots[i], slots[rng.below(static_cast<std::uint32_t>(i + 1))]);
                    std::uint8_t stoolVar[4];
                    for (auto& v : stoolVar) v = static_cast<std::uint8_t>(rng.below(2));
                    const int nCartons = rng.intRange(0, 3);
                    double cl[3], cw[3], ch[3], cy[3];
                    std::uint8_t cv[3];
                    for (int i = 0; i < 3; ++i) {
                        cl[i] = rng.range(0.3, 0.6);
                        cw[i] = rng.range(0.3, 0.6);
                        ch[i] = rng.range(0.25, 0.5);
                        cy[i] = rng.range(-20.0, 20.0) * kDeg;
                        cv[i] = static_cast<std::uint8_t>(rng.below(3));
                    }
                    q.push_back(mk(ClutterKind::Stall, 2.0, protrude - stall.wid * 0.5, 0.0, stall, var));
                    const double slotT[4] = {0.45, 0.45, 3.55, 3.55};
                    const double slotD[4] = {protrude - 0.25, protrude - 0.85, protrude - 0.25, protrude - 0.85};
                    for (int i = 0; i < nStools; ++i) {
                        const int s = slots[i];
                        q.push_back(mk(ClutterKind::Stool, slotT[s], slotD[s], 0.0, stool, stoolVar[i]));
                    }
                    for (int i = 0; i < nCartons; ++i) {
                        Proto c = mk(ClutterKind::Carton, 1.3 + 0.7 * i, protrude - stall.wid - 0.4, cy[i],
                                     {cl[i], cw[i], ch[i]}, cv[i]);
                        const double f = (cl[i] * cw[i] * ch[i] - cartonVMin) / (cartonVMax - cartonVMin);
                        c.mass = p.cartonMassMin + (p.mass[static_cast<int>(ClutterKind::Carton)] - p.cartonMassMin) * f;
                        q.push_back(c);
                    }
                    break;
                }
                case ClutterGroup::Bins: {
                    // 垃圾点：分类垃圾桶贴着路缘并排（四种颜色按顺序），旁边几袋垃圾
                    const int n = rng.intRange(p.binMin, std::max(p.binMin, p.binMax));
                    const auto start = static_cast<int>(rng.below(4));
                    const int nb = rng.intRange(0, 3);
                    double bd[3], by[3];
                    for (int i = 0; i < 3; ++i) {
                        bd[i] = rng.range(0.3, 0.6);
                        by[i] = rng.range(-30.0, 30.0) * kDeg;
                    }
                    for (int i = 0; i < n; ++i)
                        q.push_back(mk(ClutterKind::Bin, 0.35 + i * 0.7, 0.4, 0.0, bin,
                                       static_cast<std::uint8_t>((start + i) % 4)));
                    for (int i = 0; i < nb; ++i)
                        q.push_back(mk(ClutterKind::Bag, n * 0.7 + 0.35 + i * 0.6, bd[i], by[i], bag, 0));
                    break;
                }
                case ClutterGroup::Cartons: {
                    // 纸箱堆：大小不一的快递纸箱散在路缘边上
                    const int n = rng.intRange(p.cartonMin, std::max(p.cartonMin, p.cartonMax));
                    double t = 0.0, prevR = 0.0;
                    for (int i = 0; i < n; ++i) {
                        const double l = rng.range(0.3, 0.6), w = rng.range(0.3, 0.6), h = rng.range(0.25, 0.5);
                        const double r = 0.5 * std::sqrt(l * l + w * w);
                        const double gap = rng.range(0.05, 0.3);
                        const double d = rng.range(r + 0.05, std::max(r + 0.05, 1.0));
                        const double y = rng.range(-25.0, 25.0) * kDeg;
                        const auto var = static_cast<std::uint8_t>(rng.below(3));
                        t += (i == 0 ? r : prevR + r + gap);
                        prevR = r;
                        Proto c = mk(ClutterKind::Carton, t, d, y, {l, w, h}, var);
                        const double f = (l * w * h - cartonVMin) / (cartonVMax - cartonVMin);
                        c.mass = p.cartonMassMin + (p.mass[static_cast<int>(ClutterKind::Carton)] - p.cartonMassMin) * f;
                        q.push_back(c);
                    }
                    break;
                }
            }
            // ===== ② 组内互不重叠：后放的往前挪，直到不碰前面的（不用随机数）=====
            for (size_t i = 1; i < q.size(); ++i) {
                for (int tries = 0; tries < 60; ++tries) {
                    bool hit = false;
                    for (size_t j = 0; j < i && !hit; ++j) {
                        Contact c;
                        Obb2 a = localObb(q[i]), b = localObb(q[j]);
                        a.halfU += 0.03;  // 留 3 cm 缝
                        a.halfV += 0.03;
                        hit = obbVsObb(a, b, c);
                    }
                    if (!hit) break;
                    q[i].t += 0.1;
                }
            }
            double t0 = 1e9, t1 = -1e9, d0 = 1e9, d1 = -1e9;
            for (const Proto& x : q) extents(x, t0, t1, d0, d1);
            // 沿路的位置：在两头留出 junctionClear 后的范围里均匀（uPos 在最前面就抽好了）
            const double span = t1 - t0;
            const double room = g.len - 2.0 * p.junctionClear - span;
            if (room < 0.0) continue;  // 这段路太短，放不下这一组
            const double shift = p.junctionClear + uPos * room - t0;
            t0 += shift;
            t1 += shift;
            for (Proto& x : q) x.t += shift;
            // 小路中间（D068）：整组横着挪，让它的中心落在「中线 ± midJitter」处，再收紧到两侧都留 midFree。
            // 组比「路宽 − 2 × midFree」还宽就放不下，整组丢掉
            if (middle) {
                const double lo = p.midFree - d0, hi = g.width - p.midFree - d1;  // 整组横移量的允许范围
                if (lo > hi) continue;
                const double want = g.width * 0.5 + (2.0 * uMid - 1.0) * p.midJitter - 0.5 * (d0 + d1);
                const double sd = std::clamp(want, lo, hi);
                d0 += sd;
                d1 += sd;
                for (Proto& x : q) x.d += sd;
            }

            // ===== ③ 检查避让（不合格就整组丢掉，不重抽）=====
            const glm::dvec2 lat = g.N * static_cast<double>(side);
            auto toWorld = [&](double t, double d) { return g.c0 + g.A * t + lat * (g.width * 0.5 - d); };
            const glm::dvec2 w0 = toWorld(t0, d0), w1 = toWorld(t1, d1);
            const glm::dvec2 wMin = glm::min(w0, w1), wMax = glm::max(w0, w1);
            bool ok = true;
            ok = ok && (middle || d1 <= g.width - p.minFree);  // 中间的组上面已经保证两侧各 midFree
            ok = ok && (g.cls != RoadClass::Major || d1 <= g.width * 0.5 - p.laneBand);
            ok = ok && d0 >= -(city.params.sidewalkM - 0.2);
            ok = ok && wMin.x >= city.mapMin.x + 0.05 && wMin.y >= city.mapMin.y + 0.05 && wMax.x <= city.mapMax.x - 0.05 &&
                 wMax.y <= city.mapMax.y - 0.05;
            ok = ok && distPointRect(spawn, wMin, wMax) >= p.spawnClear;
            for (const auto& s : spots) ok = ok && distPointRect(s, wMin, wMax) >= p.spotClear;
            if (ok && road) {
                for (const auto& b : road->bumps()) {
                    const glm::dvec2 bMin = glm::min(b.a, b.b) - glm::dvec2(b.width * 0.5 + p.eventClear);
                    const glm::dvec2 bMax = glm::max(b.a, b.b) + glm::dvec2(b.width * 0.5 + p.eventClear);
                    if (wMin.x < bMax.x && wMax.x > bMin.x && wMin.y < bMax.y && wMax.y > bMin.y) ok = false;
                }
                for (const auto& dp : road->dips())
                    if (distPointRect(dp.center, wMin, wMax) < dp.radius + p.eventClear) ok = false;
            }
            for (const Placed& o : placed) {
                if (!ok) break;
                if (o.seg != static_cast<int>(si)) continue;
                if (middle || o.middle) {
                    // 有一组在路中间：沿路范围（加 groupGap）不能和这段路上的任何一组重叠，否则某一侧的通路会被挤窄
                    if (t0 < o.t1 + p.groupGap && t1 > o.t0 - p.groupGap) ok = false;
                } else if (o.side == side) {
                    if (t0 < o.t1 + p.groupGap && t1 > o.t0 - p.groupGap) ok = false;  // 同一侧太挤
                } else if (t0 < o.t1 && t1 > o.t0 && d1 + o.dMax > g.width - p.minFree) {
                    ok = false;  // 两侧对着伸进来，中间的通路不够
                }
            }
            if (!ok) continue;

            // ===== ④ 放下：局部 → 世界 =====
            placed.push_back({static_cast<int>(si), side, t0, t1, d1, middle});
            const auto group = static_cast<ClutterGroup>(type);
            ++out.groupCount[static_cast<size_t>(type)];
            for (const Proto& x : q) {
                const glm::dvec2 c = toWorld(x.t, x.d);
                const glm::dvec2 dir = g.A * std::cos(x.ang) - lat * std::sin(x.ang);  // 长边方向（世界）
                const double yaw = std::atan2(-dir.x, -dir.y);                         // fwd(yaw) = dir
                if (x.isStatic) {
                    ClutterStall st;
                    const glm::dvec2 h = glm::abs(g.A) * (x.len * 0.5) + glm::abs(lat) * (x.wid * 0.5);
                    st.box = {c - h, c + h};
                    st.yaw = std::atan2(lat.x, lat.y);  // 正面朝路中间（−lat 方向）
                    st.variant = x.variant;
                    st.groupId = groupId;
                    out.stalls.push_back(st);
                    continue;
                }
                ClutterItem it;
                it.kind = x.kind;
                it.group = group;
                it.groupId = groupId;
                it.variant = x.variant;
                it.len = x.len;
                it.wid = x.wid;
                it.height = x.height;
                it.middle = middle;
                out.items.push_back(it);
                Body2 b;
                b.pos = c;
                b.yaw = yaw;
                b.invMass = 1.0 / x.mass;
                b.invInertia = 1.0 / boxInertia(x.mass, x.len, x.wid);
                b.halfLen = x.len * 0.5;
                b.halfWid = x.wid * 0.5;
                b.slideDecel = p.decel[static_cast<int>(x.kind)];
                out.bodies.push_back(b);
            }
            ++groupId;
        }
    }
    return out;
}

// ======================= ClutterWorld =======================

void ClutterWorld::clear() {
    m_layout = {};
    m_dyn.bodies.clear();
    m_prevPos.clear();
    m_prevYaw.clear();
    m_active.clear();
    m_maxPen = 0.0;
}

void ClutterWorld::build(ClutterLayout layout, const ClutterParams& p, const glm::dvec2& mapMin, const glm::dvec2& mapMax) {
    m_layout = std::move(layout);
    m_p = p;
    m_dyn.restitution = p.restitution;
    m_dyn.friction = p.friction;
    m_gridMin = mapMin - glm::dvec2(10.0);
    m_nx = std::max(1, static_cast<int>(std::ceil((mapMax.x - mapMin.x + 20.0) / m_cell)));
    m_nz = std::max(1, static_cast<int>(std::ceil((mapMax.y - mapMin.y + 20.0) / m_cell)));
    reset();
}

void ClutterWorld::reset() {
    m_dyn.bodies = m_layout.bodies;
    m_prevPos.clear();
    m_prevYaw.clear();
    for (const Body2& b : m_dyn.bodies) {
        m_prevPos.push_back(b.pos);
        m_prevYaw.push_back(b.yaw);
    }
    m_active.assign(m_dyn.bodies.size(), 0);
    m_maxPen = 0.0;
    m_gridValid = false;  // 位置全换了
}

std::vector<Aabb2> ClutterWorld::stallColliders() const {
    std::vector<Aabb2> out;
    for (const auto& s : m_layout.stalls) out.push_back(s.box);
    return out;
}

void ClutterWorld::buildGrid() {
    // 计数排序（CSR）：每个格子里的编号按从小到大排，遍历顺序固定
    const int cells = m_nx * m_nz;
    m_cellStart.assign(static_cast<size_t>(cells) + 1, 0);
    m_cellItems.resize(m_dyn.bodies.size());
    auto cellOf = [&](const glm::dvec2& p) {
        const int ix = std::clamp(static_cast<int>(std::floor((p.x - m_gridMin.x) / m_cell)), 0, m_nx - 1);
        const int iz = std::clamp(static_cast<int>(std::floor((p.y - m_gridMin.y) / m_cell)), 0, m_nz - 1);
        return ix + iz * m_nx;
    };
    for (const Body2& b : m_dyn.bodies) ++m_cellStart[static_cast<size_t>(cellOf(b.pos)) + 1];
    for (int c = 0; c < cells; ++c) m_cellStart[static_cast<size_t>(c) + 1] += m_cellStart[static_cast<size_t>(c)];
    m_cellFill.assign(m_cellStart.begin(), m_cellStart.end() - 1);
    for (size_t i = 0; i < m_dyn.bodies.size(); ++i)
        m_cellItems[static_cast<size_t>(m_cellFill[static_cast<size_t>(cellOf(m_dyn.bodies[i].pos))]++)] = static_cast<int>(i);
}

template <class F>
void ClutterWorld::forNear(const glm::dvec2& p, double r, F&& f) const {
    // 查 p 周围 r + 最大杂物半径（围挡的半对角线约 1.01 m）以内的格子
    const double R = r + 1.1;
    const int x0 = std::clamp(static_cast<int>(std::floor((p.x - R - m_gridMin.x) / m_cell)), 0, m_nx - 1);
    const int x1 = std::clamp(static_cast<int>(std::floor((p.x + R - m_gridMin.x) / m_cell)), 0, m_nx - 1);
    const int z0 = std::clamp(static_cast<int>(std::floor((p.y - R - m_gridMin.y) / m_cell)), 0, m_nz - 1);
    const int z1 = std::clamp(static_cast<int>(std::floor((p.y + R - m_gridMin.y) / m_cell)), 0, m_nz - 1);
    for (int z = z0; z <= z1; ++z)
        for (int x = x0; x <= x1; ++x) {
            const int c = x + z * m_nx;
            for (int k = m_cellStart[static_cast<size_t>(c)]; k < m_cellStart[static_cast<size_t>(c) + 1]; ++k)
                f(m_cellItems[static_cast<size_t>(k)]);
        }
}

void ClutterWorld::step(double dt, const std::vector<Aabb2>& statics, const std::vector<MovingObb>* cars) {
    auto& B = m_dyn.bodies;
    const double e = m_p.restitution, mu = m_p.friction;
    bool anyAwake = false;
    for (size_t i = 0; i < B.size(); ++i) {
        m_prevPos[i] = B[i].pos;
        m_prevYaw[i] = B[i].yaw;
        m_active[i] = B[i].awake ? 1 : 0;  // 玩家上一步撞醒的也在这里（玩家推动过的杂物都会被叫醒）
        anyAwake = anyAwake || B[i].awake;
    }
    // ① 地面摩擦下走一步
    for (Body2& b : B) integrate(b, m_p.spinDecel, dt);
    // 全都睡着、上一步也没有谁被挪过：位置和上次建网格时一样，网格不用重建（结果逐位相同）
    if (anyAwake || !m_gridValid) buildGrid();
    auto radius = [](const Body2& b) { return std::sqrt(b.halfLen * b.halfLen + b.halfWid * b.halfWid); };

    // ② 汽车推杂物：汽车当作推不动、转不动的刚体（只有速度），杂物的推出全部给杂物（默认假设 7）
    if (cars) {
        for (const MovingObb& car : *cars) {
            const double rc = std::sqrt(car.box.halfU * car.box.halfU + car.box.halfV * car.box.halfV);
            forNear(car.box.center, rc, [&](int j) {
                Body2& b = B[static_cast<size_t>(j)];
                if (glm::length(b.pos - car.box.center) > rc + radius(b)) return;
                Contact c;
                const Obb2 ob = b.obb();
                if (!obbVsObb(ob, car.box, c)) return;
                const glm::dvec2 cp = contactPoint(ob, car.box, c);
                b.pos += c.normal * (c.depth + 1e-3);
                Body2 k;
                k.pos = car.box.center;
                k.vel = car.vel;
                applyImpulse(b, k, cp, c.normal, e, mu);
                m_active[static_cast<size_t>(j)] = 1;
            });
        }
    }

    // ③ 杂物 ↔ 杂物：至少一边在动的对。推出按 1/m 分摊，冲量带两边的转动。挤成一串时多迭代几遍
    for (int iter = 0; iter < 4; ++iter) {
        for (size_t i = 0; i < B.size(); ++i) {
            if (!m_active[i]) continue;
            const double ri = radius(B[i]);
            forNear(B[i].pos, ri, [&](int jj) {
                const auto j = static_cast<size_t>(jj);
                if (j == i || (m_active[j] && j < i)) return;  // 两个都在动的对只处理一次
                Body2& a = B[i];
                Body2& b = B[j];
                if (glm::length(a.pos - b.pos) > ri + radius(b)) return;
                Contact c;
                const Obb2 oa = a.obb(), ob = b.obb();
                if (!obbVsObb(oa, ob, c)) return;
                const glm::dvec2 cp = contactPoint(oa, ob, c);
                separate(a, b, c.normal, c.depth);
                applyImpulse(a, b, cp, c.normal, e, mu);
                if (b.awake) m_active[j] = 1;
            });
        }
    }

    // ④ 杂物 ↔ 楼、墙、灯杆、路边摊：全部推给杂物，法向按 e 反弹、切向摩擦。最后做，保证这一步结束时不穿墙
    m_maxPen = 0.0;
    for (size_t i = 0; i < B.size(); ++i) {
        if (!m_active[i]) continue;
        Body2& b = B[i];
        const double r = radius(b);
        for (int iter = 0; iter < 4; ++iter) {
            const Obb2 ob = b.obb();
            int best = -1;
            Contact bc;
            for (size_t k = 0; k < statics.size(); ++k) {
                const Aabb2& s = statics[k];
                if (b.pos.x + r < s.min.x || b.pos.x - r > s.max.x || b.pos.y + r < s.min.y || b.pos.y - r > s.max.y) continue;
                Contact c;
                if (obbVsAabb(ob, s, c) && (best < 0 || c.depth > bc.depth)) {
                    best = static_cast<int>(k);
                    bc = c;
                }
            }
            if (best < 0) break;
            const Aabb2& s = statics[static_cast<size_t>(best)];
            Obb2 so;
            so.center = s.center();
            so.halfU = s.half().x;
            so.halfV = s.half().y;
            const glm::dvec2 cp = contactPoint(ob, so, bc);
            b.pos += bc.normal * (bc.depth + 1e-3);
            Body2 wall;
            wall.pos = so.center;
            applyImpulse(b, wall, cp, bc.normal, e, mu);
        }
        const Obb2 ob = b.obb();
        for (const Aabb2& s : statics) {
            if (b.pos.x + r < s.min.x || b.pos.x - r > s.max.x || b.pos.y + r < s.min.y || b.pos.y - r > s.max.y) continue;
            Contact c;
            if (obbVsAabb(ob, s, c)) m_maxPen = std::max(m_maxPen, c.depth);
        }
    }
    // 这一步参与过碰撞的杂物都可能挪过（② ③ ④ 的推出不一定把它叫醒），下一步要重建网格
    m_gridValid = std::find(m_active.begin(), m_active.end(), char(1)) == m_active.end();
}

int ClutterWorld::awakeCount() const {
    int n = 0;
    for (const Body2& b : m_dyn.bodies) n += b.awake ? 1 : 0;
    return n;
}

int ClutterWorld::movedCount(double th) const {
    int n = 0;
    for (size_t i = 0; i < m_dyn.bodies.size(); ++i)
        n += glm::length(m_dyn.bodies[i].pos - m_layout.bodies[i].pos) > th ? 1 : 0;
    return n;
}

std::uint64_t ClutterWorld::hash() const {
    std::uint64_t h = 1469598103934665603ull;
    auto feed = [&](double v) {
        std::uint64_t bits;
        std::memcpy(&bits, &v, sizeof(bits));
        for (int k = 0; k < 8; ++k) {
            h ^= (bits >> (8 * k)) & 0xffu;
            h *= 1099511628211ull;
        }
    };
    for (const Body2& b : m_dyn.bodies) {
        feed(b.pos.x);
        feed(b.pos.y);
        feed(b.yaw);
    }
    return h;
}

}  // namespace ride
