#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

#include "ride/cars.h"
#include "ride/city_gen.h"
#include "ride/clutter.h"
#include "ride/road_surface.h"
#include "ride/traffic.h"

using namespace ride;

// T017 A1、A5、A6c：杂物的摆放和杂物世界
namespace {

struct World {
    CityLayout city;
    RoadSurface road;
    ClutterLayout clutter;
    explicit World(std::uint64_t seed, const std::vector<glm::dvec2>& spots = {}, ClutterParams p = {}) {
        city = generateCity(CityParams{}, seed);
        road = buildCityRoad(city, RoadParams{}, seed);
        clutter = generateClutter(city, &road, p, seed, spots, city.spawn);
    }
};

void corners(const Obb2& b, glm::dvec2 out[4]) {
    const glm::dvec2 eu = b.u * b.halfU, ev = b.v * b.halfV;
    out[0] = b.center + eu + ev;
    out[1] = b.center + eu - ev;
    out[2] = b.center - eu - ev;
    out[3] = b.center - eu + ev;
}

double distPointObb(const glm::dvec2& p, const Obb2& b) {
    const glm::dvec2 d = p - b.center;
    const double u = std::clamp(glm::dot(d, b.u), -b.halfU, b.halfU);
    const double v = std::clamp(glm::dot(d, b.v), -b.halfV, b.halfV);
    return glm::length(p - (b.center + b.u * u + b.v * v));
}

Obb2 stallObb(const ClutterStall& s) {
    Obb2 o;
    o.center = s.box.center();
    o.halfU = s.box.half().x;
    o.halfV = s.box.half().y;
    return o;
}

// 所有杂物（含路边摊）的碰撞盒
std::vector<Obb2> allBoxes(const ClutterLayout& c) {
    std::vector<Obb2> out;
    for (const Body2& b : c.bodies) out.push_back(b.obb());
    for (const auto& s : c.stalls) out.push_back(stallObb(s));
    return out;
}

}  // namespace

TEST_CASE("杂物 A1：同一种子两次生成完全相同；8 种都有；小路比大路密") {
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        CAPTURE(seed);
        World a(seed), b(seed);
        REQUIRE(a.clutter.bodies.size() == b.clutter.bodies.size());
        for (size_t i = 0; i < a.clutter.bodies.size(); ++i) {
            CHECK(a.clutter.bodies[i].pos == b.clutter.bodies[i].pos);
            CHECK(a.clutter.bodies[i].yaw == b.clutter.bodies[i].yaw);
        }
        // A6c：8 种杂物每种至少一件
        std::array<int, kClutterKinds> kinds{};
        for (const auto& it : a.clutter.items) ++kinds[static_cast<size_t>(it.kind)];
        kinds[static_cast<size_t>(ClutterKind::Stall)] = static_cast<int>(a.clutter.stalls.size());
        for (int k = 0; k < kClutterKinds; ++k) {
            CAPTURE(clutterKindName(static_cast<ClutterKind>(k)));
            CHECK(kinds[static_cast<size_t>(k)] > 0);
        }
        const size_t total = a.clutter.bodies.size() + a.clutter.stalls.size();
        CHECK(total > 200);
        CHECK(total < 600);
        // 小路比大路密：按每段路的件数比
        int minorItems = 0, majorItems = 0, minorSegs = 0, majorSegs = 0;
        std::vector<Rect2> minorRects, majorRects;
        for (const auto& ar : a.city.areas) {
            if (ar.kind != CityArea::Kind::RoadSegment) continue;
            (ar.cls == RoadClass::Major ? majorRects : minorRects).push_back(boundsOf(ar.poly));
        }
        minorSegs = static_cast<int>(minorRects.size());
        majorSegs = static_cast<int>(majorRects.size());
        auto nearRect = [](const glm::dvec2& p, const Rect2& r) {
            return p.x > r.min.x - 3.0 && p.x < r.max.x + 3.0 && p.y > r.min.y - 3.0 && p.y < r.max.y + 3.0;
        };
        for (const Body2& bd : a.clutter.bodies) {
            bool done = false;
            for (const auto& r : minorRects)
                if (!done && nearRect(bd.pos, r)) { ++minorItems; done = true; }
            for (const auto& r : majorRects)
                if (!done && nearRect(bd.pos, r)) { ++majorItems; done = true; }
        }
        MESSAGE("seed ", seed, "：每段小路 ", static_cast<double>(minorItems) / minorSegs, " 件，每段大路 ", static_cast<double>(majorItems) / majorSegs, " 件");
        // 卡片 A1 只要求「比大路密」。1.5 倍是写测试时定的门槛；D068 小路中间的组占满整段路宽，同段别的组放不下的多了，
        // 种子 1 从 1.5 倍以上降到 1.39 倍（其余种子 2.4–7 倍），门槛改成 1.3 倍
        CHECK(static_cast<double>(minorItems) / minorSegs > 1.3 * static_cast<double>(majorItems) / majorSegs);
    }
}

TEST_CASE("杂物 A1：避让距离、横截面通路、不伸进车道带、互不重叠、不压楼") {
    ClutterParams p;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        CAPTURE(seed);
        // 假的订单候选点：每段路两侧离路缘 1.5 m 各取中点（delivery 的取法是每侧 3 个）
        World probe(seed);
        std::vector<glm::dvec2> spots;
        for (const auto& ar : probe.city.areas) {
            if (ar.kind != CityArea::Kind::RoadSegment) continue;
            const Rect2 r = boundsOf(ar.poly);
            const glm::dvec2 c = r.center(), s = r.size();
            if (s.y > s.x) {
                spots.push_back({r.min.x + 1.5, c.y});
                spots.push_back({r.max.x - 1.5, c.y});
            } else {
                spots.push_back({c.x, r.min.y + 1.5});
                spots.push_back({c.x, r.max.y - 1.5});
            }
        }
        World w(seed, spots);
        const auto boxes = allBoxes(w.clutter);
        REQUIRE(!boxes.empty());
        // 和 boxes 一一对应：这一件是不是摆在小路中间的组（D068；路边摊排在最后，都不是）
        std::vector<bool> isMid(boxes.size(), false);
        for (size_t i = 0; i < w.clutter.items.size(); ++i) isMid[i] = w.clutter.items[i].middle;
        std::vector<Rect2> junctions, segments;
        for (const auto& ar : w.city.areas) {
            if (ar.kind == CityArea::Kind::Junction) junctions.push_back(boundsOf(ar.poly));
            if (ar.kind == CityArea::Kind::RoadSegment) segments.push_back(boundsOf(ar.poly));
        }
        const auto poles = TrafficLights::build(w.city, TrafficParams{}, seed).poleColliders();
        for (const Obb2& o : boxes) {
            // 出生点、订单点
            CHECK(distPointObb(w.city.spawn, o) >= p.spawnClear - 1e-9);
            for (const auto& s : spots) CHECK(distPointObb(s, o) >= p.spotClear - 1e-9);
            // 路口方块（停止线、灯杆都在它旁边 1.5 m 以内）
            glm::dvec2 c[4];
            corners(o, c);
            for (const auto& j : junctions)
                for (const auto& q : c) {
                    const double dx = std::max({j.min.x - q.x, 0.0, q.x - j.max.x});
                    const double dz = std::max({j.min.y - q.y, 0.0, q.y - j.max.y});
                    CHECK(std::hypot(dx, dz) >= p.junctionClear - 1e-6);
                }
            for (const auto& pl : poles) {
                Contact ct;
                CHECK_FALSE(obbVsAabb(o, pl, ct));
            }
            // 减速带、坑洼、井盖
            for (const auto& b : w.road.bumps()) {
                const glm::dvec2 ab = b.b - b.a;
                for (const auto& q : c) {
                    const double u = std::clamp(glm::dot(q - b.a, ab) / glm::dot(ab, ab), 0.0, 1.0);
                    CHECK(glm::length(q - (b.a + ab * u)) >= b.width * 0.5 + p.eventClear - 1e-6);
                }
            }
            for (const auto& d : w.road.dips()) CHECK(distPointObb(d.center, o) >= d.radius + p.eventClear - 1e-6);
            // 不压楼
            for (const auto& v : w.city.volumes) {
                const Rect2 r = boundsOf(v.footprint);
                Contact ct;
                CHECK_FALSE(obbVsAabb(o, Aabb2{r.min, r.max}, ct));
            }
        }
        // 互不重叠（摆好时就嵌在一起，一碰就会炸开）
        for (size_t i = 0; i < boxes.size(); ++i)
            for (size_t j = i + 1; j < boxes.size(); ++j) {
                if (glm::length(boxes[i].center - boxes[j].center) > 3.0) continue;
                Contact ct;
                CHECK_FALSE(obbVsObb(boxes[i], boxes[j], ct));
            }
        // 横截面通路：沿每段路每隔 0.25 m 取一个横截面，量路面上被杂物占掉的两端以后，中间还剩多宽。
        // 贴路缘的杂物从两边往里占，中间至少留 minFree；摆在小路中间的组（D068）离两边的路缘、
        // 也离同一横截面上贴路缘的杂物各至少 midFree
        int midSections = 0;
        for (const auto& ar : w.city.areas) {
            if (ar.kind != CityArea::Kind::RoadSegment) continue;
            const Rect2 r = boundsOf(ar.poly);
            const bool vert = r.size().y > r.size().x;
            const double len = vert ? r.size().y : r.size().x;
            // 粗筛：只看中心在这段路（往外扩 3 m）附近的盒子
            std::vector<size_t> near;
            for (size_t i = 0; i < boxes.size(); ++i) {
                const Obb2& o = boxes[i];
                if (o.center.x > r.min.x - 4.0 && o.center.x < r.max.x + 4.0 && o.center.y > r.min.y - 4.0 &&
                    o.center.y < r.max.y + 4.0)
                    near.push_back(i);
            }
            double worstFree = 1e9, worstBand = 1e9, worstMid = 1e9;
            for (double t = 0.0; t <= len; t += 0.25) {
                double lo = vert ? r.min.x : r.min.y, hi = vert ? r.max.x : r.max.y;  // 通路的两边
                const double mid = (lo + hi) * 0.5;
                double mLo = 1e9, mHi = -1e9;  // 中间那组在这个横截面上占的范围
                const glm::dvec2 a = vert ? glm::dvec2(r.min.x - 3.0, r.min.y + t) : glm::dvec2(r.min.x + t, r.min.y - 3.0);
                const glm::dvec2 b = vert ? glm::dvec2(r.max.x + 3.0, r.min.y + t) : glm::dvec2(r.min.x + t, r.max.y + 3.0);
                for (size_t i : near) {
                    const Obb2& o = boxes[i];
                    // 这个横截面（一条线段）穿过杂物盒子的那一段：在线段上采样，找落在盒子里的点
                    if (std::abs(vert ? o.center.y - a.y : o.center.x - a.x) > o.halfU + o.halfV) continue;
                    for (int k = 0; k <= 200; ++k) {
                        const glm::dvec2 q = a + (b - a) * (k / 200.0);
                        if (distPointObb(q, o) > 1e-9) continue;
                        const double x = vert ? q.x : q.y;
                        if (isMid[i]) {
                            mLo = std::min(mLo, x);
                            mHi = std::max(mHi, x);
                        } else if (x < mid) {
                            lo = std::max(lo, x);
                        } else {
                            hi = std::min(hi, x);
                        }
                    }
                }
                if (mLo <= mHi) {
                    ++midSections;
                    CHECK(ar.cls == RoadClass::Minor);
                    worstMid = std::min({worstMid, mLo - lo, hi - mHi});
                } else {
                    worstFree = std::min(worstFree, hi - lo);
                }
                if (ar.cls == RoadClass::Major) worstBand = std::min({worstBand, mid - lo, hi - mid});
            }
            CHECK(worstFree >= p.minFree - 0.1);  // 采样步长约 0.07 m
            CHECK(worstMid >= p.midFree - 0.1);
            if (ar.cls == RoadClass::Major) CHECK(worstBand >= p.laneBand - 0.1);
        }
        CHECK(midSections > 0);
    }
}

TEST_CASE("杂物 D068：小路上单车排、施工区、纸箱堆摆中间；路边摊、垃圾点贴路缘；关掉时大路上的组不变") {
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        CAPTURE(seed);
        World w(seed);
        std::map<int, int> barriersOf;  // 中间的施工区：组号 → 围挡块数
        int midItems = 0;
        for (const auto& it : w.clutter.items) {
            if (!it.middle) continue;
            ++midItems;
            CHECK((it.group == ClutterGroup::Bikes || it.group == ClutterGroup::Works || it.group == ClutterGroup::Cartons));
            if (it.kind == ClutterKind::Barrier) ++barriersOf[it.groupId];
        }
        CHECK(midItems > 0);
        // 中间的施工区四面都有围挡：长边两排各 k 块 + 两头各 1 块 = 2k + 2（贴路缘的是 k + 2）
        for (const auto& [gid, n] : barriersOf) CHECK(n % 2 == 0);
        // 关掉「摆中间」：主流的随机数一个没变，所以贴路缘的组大多还在原处（中间的组改占路段的方式，
        // 同一段路上别的组放不放得下可能变，只占少数）
        ClutterParams off;
        off.minorMiddle = false;
        World o(seed, {}, off);
        for (const auto& it : o.clutter.items) CHECK_FALSE(it.middle);
        size_t same = 0, curb = 0;
        for (size_t i = 0; i < w.clutter.items.size(); ++i) {
            if (w.clutter.items[i].middle) continue;
            ++curb;
            for (const Body2& c : o.clutter.bodies)
                if (w.clutter.bodies[i].pos == c.pos && w.clutter.bodies[i].yaw == c.yaw) { ++same; break; }
        }
        CHECK(static_cast<double>(same) >= 0.8 * static_cast<double>(curb));
    }
}

TEST_CASE("杂物 A1：关掉时一件都没有；丢掉一组不改别的组（先抽后查）") {
    ClutterParams off;
    off.enabled = false;
    World w(1, {}, off);
    CHECK(w.clutter.bodies.empty());
    CHECK(w.clutter.stalls.empty());
    // delivery 多了避让点：放下的组是 city 的子集，位置一位不差（D066）
    World city(3);
    std::vector<glm::dvec2> spots;
    for (size_t i = 0; i < city.clutter.bodies.size(); i += 40) spots.push_back(city.clutter.bodies[i].pos);
    World del(3, spots);
    CHECK(del.clutter.bodies.size() < city.clutter.bodies.size());
    size_t found = 0;
    for (const Body2& b : del.clutter.bodies)
        for (const Body2& c : city.clutter.bodies)
            if (b.pos == c.pos && b.yaw == c.yaw) { ++found; break; }
    // 同一段路上，前一组被丢掉可能让后一组放得下（「同侧间隔」「对面通路」看的是已放下的组），这种只占极少数
    CHECK(static_cast<double>(found) >= 0.9 * static_cast<double>(del.clutter.bodies.size()));
}

TEST_CASE("杂物世界：没人碰时一直睡着，位置一位不变；reset 回原位") {
    World w(1);
    ClutterWorld cw;
    cw.build(w.clutter, ClutterParams{}, w.city.mapMin, w.city.mapMax);
    const auto statics = cityColliders(w.city);
    const std::uint64_t h0 = cw.hash();
    for (int i = 0; i < 600; ++i) cw.step(1.0 / 120.0, statics, nullptr);
    CHECK(cw.hash() == h0);
    CHECK(cw.awakeCount() == 0);
    CHECK(cw.maxPen() == 0.0);
    // 踢一辆单车：滑出去、停下、睡着；reset 回原位
    cw.dyn()->bodies[0].vel = {3.0, 0.0};
    cw.dyn()->bodies[0].awake = true;
    for (int i = 0; i < 600; ++i) cw.step(1.0 / 120.0, statics, nullptr);
    CHECK(cw.awakeCount() == 0);
    CHECK(cw.hash() != h0);
    CHECK(cw.movedCount(0.05) >= 1);  // 单车排成一排，冲量大半传给了旁边的，自己滑不远
    CHECK(cw.maxPen() < 0.01);
    cw.reset();
    CHECK(cw.hash() == h0);
}

TEST_CASE("杂物世界：一排单车多米诺，被撞的带动旁边的；10 秒后都停下，不嵌进楼") {
    World w(2);
    ClutterWorld cw;
    cw.build(w.clutter, ClutterParams{}, w.city.mapMin, w.city.mapMax);
    const auto statics = cityColliders(w.city);
    // 找一排单车（同一组、至少 3 辆），沿着排的方向猛推第一辆
    const auto& items = w.clutter.items;
    int first = -1, count = 0;
    for (size_t i = 0; i < items.size() && first < 0; ++i) {
        if (items[i].kind != ClutterKind::Bike) continue;
        int n = 0;
        for (const auto& it : items) n += it.groupId == items[i].groupId ? 1 : 0;
        if (n >= 3) { first = static_cast<int>(i); count = n; }
    }
    REQUIRE(first >= 0);
    auto& B = cw.dyn()->bodies;
    const glm::dvec2 dir = glm::normalize(B[static_cast<size_t>(first) + 1].pos - B[static_cast<size_t>(first)].pos);
    B[static_cast<size_t>(first)].vel = dir * 6.0;
    B[static_cast<size_t>(first)].awake = true;
    double maxPen = 0.0;
    for (int i = 0; i < 1200; ++i) {
        cw.step(1.0 / 120.0, statics, nullptr);
        maxPen = std::max(maxPen, cw.maxPen());
    }
    CHECK(cw.awakeCount() == 0);
    CHECK(cw.movedCount(0.1) >= 2);  // 至少带动了一辆
    CHECK(maxPen < 0.05);
    // 杂物之间最后不嵌在一起
    for (size_t i = 0; i < B.size(); ++i)
        for (size_t j = i + 1; j < B.size(); ++j) {
            if (glm::length(B[i].pos - B[j].pos) > 3.0) continue;
            Contact ct;
            if (obbVsObb(B[i].obb(), B[j].obb(), ct)) CHECK(ct.depth < 0.02);
        }
    (void)count;
}

TEST_CASE("杂物世界：车流开 10 分钟，被推到车道上的杂物让车推开，不穿楼；没人碰时杂物都不动") {
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        CAPTURE(seed);
        World w(seed);
        const TrafficLights lights = TrafficLights::build(w.city, TrafficParams{}, seed);
        CarTraffic cars;
        cars.build(w.city, lights, CarParams{}, seed, w.city.spawn);
        ClutterWorld cw;
        cw.build(w.clutter, ClutterParams{}, w.city.mapMin, w.city.mapMax);
        auto statics = cityColliders(w.city);
        const auto poles = lights.poleColliders();
        statics.insert(statics.end(), poles.begin(), poles.end());
        const auto stalls = cw.stallColliders();
        statics.insert(statics.end(), stalls.begin(), stalls.end());
        // 把每 15 件里的一件扔到最近的车道中间（离中线 2.5 m 的带子上）
        auto& B = cw.dyn()->bodies;
        int thrown = 0;
        std::vector<std::pair<size_t, glm::dvec2>> lanePos;  // 扔到车道上的件和扔下去的位置
        for (size_t i = 0; i < B.size(); i += 15) {
            for (const auto& ar : w.city.areas) {
                if (ar.kind != CityArea::Kind::RoadSegment || ar.cls != RoadClass::Major) continue;
                const Rect2 r = boundsOf(ar.poly);
                if (B[i].pos.x < r.min.x - 3 || B[i].pos.x > r.max.x + 3 || B[i].pos.y < r.min.y - 3 || B[i].pos.y > r.max.y + 3) continue;
                const glm::dvec2 c = r.center();
                if (r.size().y > r.size().x) B[i].pos.x = c.x + (B[i].pos.x > c.x ? 2.5 : -2.5);
                else B[i].pos.y = c.y + (B[i].pos.y > c.y ? 2.5 : -2.5);
                ++thrown;
                lanePos.emplace_back(i, B[i].pos);
                break;
            }
        }
        PlayerView pv;
        pv.present = false;
        std::vector<MovingObb> movers;
        double maxPen = 0.0;
        int stuckSteps = 0;
        const double dt = 1.0 / 120.0;
        for (int i = 0; i < 120 * 600; ++i) {
            cars.step(dt, (i + 1) * dt, lights, pv);
            cars.movers(movers);
            cw.step(dt, statics, &movers);
            maxPen = std::max(maxPen, cw.maxPen());
        }
        // 车流没有被堵死：所有车都还在动过（10 分钟里平均车速不为 0 由 T016 的测试保证；这里只看杂物有没有卡住车）
        for (const Car& c : cars.cars()) stuckSteps += c.v < 0.01 ? 1 : 0;
        CHECK(stuckSteps < static_cast<int>(cars.cars().size()));
        CHECK(maxPen < 0.06);  // 被车推着顶到灯杆上时，最多嵌进去一步
        // 车道上的杂物被车推开：离开扔下去的位置超过 0.5 m（车道带里的件数里至少一半；有的落在路口附近，车停着等红灯没碰到）
        int pushed = 0;
        for (const auto& [idx, p0] : lanePos) pushed += glm::length(B[idx].pos - p0) > 0.5 ? 1 : 0;
        CHECK(thrown > 0);
        CHECK(2 * pushed >= thrown);
        MESSAGE("seed " << seed << "：扔到车道上 " << thrown << " 件，被车推开 " << pushed << " 件，最大穿透 "
                        << maxPen * 100.0 << " cm");
    }
}
