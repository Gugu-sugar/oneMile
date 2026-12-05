#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "ride/cars.h"
#include "ride/city_gen.h"
#include "ride/clutter.h"
#include "ride/collision.h"
#include "ride/road_surface.h"
#include "ride/swarm.h"
#include "ride/traffic.h"
#include "ride/vehicle.h"

using namespace ride;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kPi = 3.14159265358979323846;

struct World {
    CityLayout city;
    TrafficLights lights;
    CarTraffic cars;
    RoadSurface road;
    ClutterLayout clutter;
    std::vector<Aabb2> statics;
    explicit World(std::uint64_t seed, bool withCars = true) {
        city = generateCity(CityParams{}, seed);
        lights = TrafficLights::build(city, TrafficParams{}, seed);
        CarParams cp;
        cp.enabled = withCars;
        if (!withCars) cp.count = 0;
        cars.build(city, lights, cp, seed, city.spawn);
        road = buildCityRoad(city, RoadParams{}, seed);
        clutter = generateClutter(city, &road, ClutterParams{}, seed, {}, city.spawn);
        statics = cityColliders(city);
        const auto poles = lights.poleColliders();
        statics.insert(statics.end(), poles.begin(), poles.end());
        for (const ClutterStall& s : clutter.stalls) statics.push_back(s.box);
    }
};

PlayerView noPlayer() {
    PlayerView pv;
    pv.present = false;
    return pv;
}

// 第一个满足「玩家这边绿灯、还剩至少 minRemain 秒」的时刻（0.25 s 一档往后找）
double greenTime(const TrafficLights& L, int approach, double minRemain, double from = 0.0) {
    for (double t = from; t < from + 200.0; t += 0.25) {
        const LightPhase ph = L.phase(approach, t);
        if (ph.color == LightColor::Green && ph.remain >= minRemain) return t;
    }
    return -1.0;
}

// 玩家从离横向路中线 startDc 处、沿 approach 的右半边车道以恒定车速 v 骑过来，每步调 checkTrigger，
// 直到触发或者骑过 30 m。返回最后一次掷骰的结果
struct Run {
    TriggerLog log;
    int steps = 0;      // 到掷骰那一步用了几步
    glm::dvec2 pos{0.0};
};
Run approachRun(RiderSwarm& sw, const World& w, int approach, double t0, double v, double startDc = 50.0) {
    const Approach& a = w.lights.approaches()[static_cast<size_t>(approach)];
    const TrafficLight& L = w.lights.lights()[static_cast<size_t>(a.light)];
    Run r;
    const glm::dvec2 lat = a.right() * (0.5 * a.halfW);
    const int rollsBefore = sw.rolls();
    for (int i = 0; i < 120 * 10; ++i) {
        const double dc = startDc - v * kDt * i;
        if (dc < startDc - 30.0) break;
        r.pos = L.center - a.n * dc + lat;
        sw.checkTrigger(t0 + kDt * (i + 1), w.lights, r.pos, a.n, v, &w.statics, &w.clutter.bodies);
        if (sw.rolls() > rollsBefore) {
            r.steps = i;
            break;
        }
    }
    r.log = sw.lastTrigger();
    return r;
}

// 所有有灯路口的来车方向里，离上一个路口足够远（≥ 60 m，能从 50 m 外骑过来）的
std::vector<int> longApproaches(const World& w) {
    std::vector<int> out;
    for (size_t i = 0; i < w.lights.approaches().size(); ++i) {
        const Approach& a = w.lights.approaches()[i];
        const TrafficLight& L = w.lights.lights()[static_cast<size_t>(a.light)];
        // 往回 60 m 还在地图里
        const glm::dvec2 back = L.center - a.n * 60.0;
        if (back.x > w.city.mapMin.x + 5 && back.x < w.city.mapMax.x - 5 && back.y > w.city.mapMin.y + 5 &&
            back.y < w.city.mapMax.y - 5)
            out.push_back(static_cast<int>(i));
    }
    return out;
}

SwarmParams always() {
    SwarmParams p;
    p.prob = 1.0;
    return p;
}
}  // namespace

TEST_CASE("骑手群：outOfView 手算（D070）") {
    const glm::dvec2 pos(0.0, 0.0), fwd(0.0, -1.0);  // 车头朝 −z，相机在 (0, 5)
    const double th = 40.0 * kPi / 180.0;
    // 正前方 45 m：在画面里
    CHECK_FALSE(outOfView({0.0, -45.0}, pos, fwd, 5.0, th));
    // 离相机 50 m 远的那一排，画面边缘在横向 50·tan 40° ≈ 41.95 m
    CHECK_FALSE(outOfView({41.9, -45.0}, pos, fwd, 5.0, th));
    CHECK(outOfView({42.0, -45.0}, pos, fwd, 5.0, th));
    CHECK(outOfView({-42.0, -45.0}, pos, fwd, 5.0, th));
    // 相机后面
    CHECK(outOfView({0.0, 6.0}, pos, fwd, 5.0, th));
}

TEST_CASE("骑手群：在离 P 约 45 m 处触发，生成点 = (D + 5)·tan 40° + 3，全部在画面外（A1、A2）") {
    const World w(1, false);
    const auto app = longApproaches(w);
    REQUIRE_FALSE(app.empty());
    int spawned = 0;
    for (int ai : app) {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        const double t0 = greenTime(w.lights, ai, 18.0);
        REQUIRE(t0 >= 0.0);
        const double v = 30.0 / 3.6;
        const Run r = approachRun(sw, w, ai, t0, v);
        REQUIRE(r.log.result != TriggerResult::None);
        if (r.log.result != TriggerResult::Spawned) continue;
        ++spawned;
        const Swarm& s = sw.swarms().back();
        // 生成点公式（手算：D = 45 → L = 50 × 0.8391 + 3 = 44.95）
        CHECK(s.L == doctest::Approx((s.D + 5.0) * std::tan(40.0 * kPi / 180.0) + 3.0).epsilon(1e-9));
        // 触发距离按横向路中线算，P 在领头那一列上：D 和 45 m 相差不超过那一列离中线的距离
        CHECK(std::abs(s.D - 45.0) <= 7.0 + v * kDt + 1e-6);
        // 车速：v玩家 × L / D，在 20–32 km/h 里
        CHECK(s.vLead == doctest::Approx(std::clamp(v * s.L / s.D, 20.0 / 3.6, 32.0 / 3.6)));
        // 每个骑手的 4 个角都在画面外
        const Approach& a = w.lights.approaches()[static_cast<size_t>(ai)];
        for (const Rider& rd : sw.riders()) {
            const Obb2 b = sw.riderObb(rd);
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sy = -1; sy <= 1; sy += 2)
                    CHECK(outOfView(b.center + b.u * (sx * b.halfU) + b.v * (sy * b.halfV), r.pos, a.n, 5.0,
                                    40.0 * kPi / 180.0));
        }
        CHECK(static_cast<int>(sw.riders().size()) >= 5);
        CHECK(static_cast<int>(sw.riders().size()) <= 9);
    }
    MESSAGE("种子 1：", app.size(), " 个有灯的长来车方向，按 30 km/h 绿灯骑过去，出了 ", spawned, " 群");
    CHECK(spawned > 0);
}

TEST_CASE("骑手群：不该出的时候不出；同样的骑法结果相同（A1）") {
    const World w(1, false);
    const auto app = longApproaches(w);
    // 找一个按默认参数能出的方向
    int ai = -1;
    double t0 = 0.0;
    for (int k : app) {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        const double t = greenTime(w.lights, k, 18.0);
        if (approachRun(sw, w, k, t, 25.0 / 3.6).log.result == TriggerResult::Spawned) {
            ai = k;
            t0 = t;
            break;
        }
    }
    REQUIRE(ai >= 0);
    SUBCASE("红灯（D074）：骑手按他们的绿灯横穿；穿越的整段时间玩家这边一直是红灯") {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        double tr = -1.0;
        for (double t = 0.0; t < 100.0; t += 0.25) {
            const LightPhase ph = w.lights.phase(ai, t);
            if (ph.color == LightColor::Red && ph.remain > 15.0) {
                tr = t;
                break;
            }
        }
        REQUIRE(tr >= 0.0);
        const Run r = approachRun(sw, w, ai, tr, 25.0 / 3.6);
        REQUIRE(r.log.result == TriggerResult::Spawned);
        CHECK(r.log.mode == 1);
        CHECK(sw.swarms().back().mode == 1);
        // 模拟到所有骑手消失：只要有骑手压在玩家那条路上（路口方块里），玩家这边就必须是红灯
        const Approach& a = w.lights.approaches()[static_cast<size_t>(ai)];
        const glm::dvec2 c = w.lights.lights()[static_cast<size_t>(a.light)].center;
        double t = tr + kDt * (r.steps + 1);
        int inside = 0;
        for (int i = 0; i < 120 * 30 && !sw.riders().empty(); ++i) {
            sw.step(kDt, noPlayer(), glm::dvec2(1e6), a.n, nullptr);
            t += kDt;
            for (const Rider& rd : sw.riders())
                if (std::abs(glm::dot(sw.riderPos(rd) - c, a.right())) < a.halfW + 0.9) {
                    ++inside;
                    CHECK(w.lights.phase(ai, t).color == LightColor::Red);
                }
        }
        CHECK(inside > 0);
    }
    SUBCASE("红灯快完了（D074：剩下的红灯不够这一群按灯过完）") {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        double tr = -1.0;
        for (double t = 0.0; t < 100.0; t += 0.05) {
            const LightPhase ph = w.lights.phase(ai, t);
            if (ph.color == LightColor::Red && ph.remain > 6.5 && ph.remain < 7.5) {
                tr = t;
                break;
            }
        }
        REQUIRE(tr >= 0.0);
        CHECK(approachRun(sw, w, ai, tr, 25.0 / 3.6).log.result == TriggerResult::NoTime);
        CHECK(sw.riders().empty());
    }
    SUBCASE("绿灯快完了（剩下的时间不够这一群过完路口）") {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        double tg = -1.0;
        for (double t = 0.0; t < 100.0; t += 0.05) {
            const LightPhase ph = w.lights.phase(ai, t);
            if (ph.color == LightColor::Green && ph.remain > 0.5 && ph.remain < 1.5) {
                tg = t;
                break;
            }
        }
        REQUIRE(tg >= 0.0);
        CHECK(approachRun(sw, w, ai, tg, 25.0 / 3.6, 46.0).log.result == TriggerResult::NoTime);
    }
    SUBCASE("太慢（8 km/h）") {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        CHECK(approachRun(sw, w, ai, t0, 8.0 / 3.6, 46.0).log.result == TriggerResult::TooSlow);
    }
    SUBCASE("概率 0") {
        SwarmParams p;
        p.prob = 0.0;
        RiderSwarm sw;
        sw.build(w.city, p, 1);
        CHECK(approachRun(sw, w, ai, t0, 25.0 / 3.6).log.result == TriggerResult::Dice);
        CHECK(sw.rolls() == 1);
    }
    SUBCASE("冷却：出过一群后 20 s 内再来一次不出，过了冷却再来出") {
        RiderSwarm sw;
        sw.build(w.city, always(), 1);
        CHECK(approachRun(sw, w, ai, t0, 25.0 / 3.6).log.result == TriggerResult::Spawned);
        // 瞬移回去再骑一次（瞬移那一步不触发，之后重新跨过 45 m）
        const double t1 = t0 + 5.0;
        CHECK(approachRun(sw, w, ai, t1, 25.0 / 3.6).log.result == TriggerResult::Cooldown);
        const double t2 = greenTime(w.lights, ai, 18.0, t0 + 21.0);
        CHECK(approachRun(sw, w, ai, t2, 25.0 / 3.6).log.result == TriggerResult::Spawned);
        CHECK(sw.events() == 2);
    }
    SUBCASE("同样的骑法两次结果相同") {
        RiderSwarm a, b;
        a.build(w.city, always(), 1);
        b.build(w.city, always(), 1);
        approachRun(a, w, ai, t0, 25.0 / 3.6);
        approachRun(b, w, ai, t0, 25.0 / 3.6);
        CHECK(a.hash() == b.hash());
        CHECK(a.riders().size() == b.riders().size());
        // 换一个种子，人数或位置不同
        RiderSwarm c;
        c.build(w.city, always(), 2);
        approachRun(c, w, ai, t0, 25.0 / 3.6);
        CHECK(c.hash() != a.hash());
    }
}

TEST_CASE("骑手群：玩家保持车速时和领头骑手同时到 P；穿越路口时横向一直是红灯；骑手不重叠、不碰杂物、会消失（A1、A2）") {
    const World w(1, false);
    const auto app = longApproaches(w);
    int checked = 0;
    for (double kmh : {20.0, 25.0, 30.0, 40.0}) {
        for (int ai : app) {
            RiderSwarm sw;
            sw.build(w.city, always(), 1);
            const double t0 = greenTime(w.lights, ai, 18.0);
            const double v = kmh / 3.6;
            const Run r = approachRun(sw, w, ai, t0, v);
            if (r.log.result != TriggerResult::Spawned) continue;
            const Swarm s = sw.swarms().back();
            const Approach& a = w.lights.approaches()[static_cast<size_t>(ai)];
            // 骑手那个方向的来车方向（同一路口、沿 s.dir 进路口的那一个）
            int crossAp = -1;
            for (int k : w.lights.lights()[static_cast<size_t>(a.light)].approaches) {
                const Approach& o = w.lights.approaches()[static_cast<size_t>(k)];
                if (glm::dot(o.n, s.dir) > 0.9) crossAp = k;
            }
            REQUIRE(crossAp >= 0);
            // 玩家保持车速沿直线骑；骑手自己走（没有车、玩家不挡路：玩家在别的车道上走直线，P 在骑手路线上，
            // 为了只量时机，让玩家不出现在骑手眼里）
            const glm::dvec2 p0 = r.pos;
            const double tPlayer = s.D / v;
            double tLead = -1.0;
            const int leadUid = sw.riders().front().uid;
            double t = t0 + kDt * (r.steps + 1);
            bool allRed = true, overlap = false;
            const double halfW = a.halfW;
            for (int i = 1; i < 120 * 40 && !sw.riders().empty(); ++i) {
                t += kDt;
                const glm::dvec2 pp = p0 + a.n * (v * kDt * i);
                sw.step(kDt, noPlayer(), pp, a.n, nullptr);
                for (const Rider& rd : sw.riders()) {
                    if (rd.uid == leadUid && tLead < 0.0 && rd.x >= s.xP) tLead = kDt * i;
                    // 在玩家那条路的路面上（路口里）时，骑手自己的方向一直是红灯
                    if (std::abs(rd.x) < halfW + 0.5 * sw.params().lengthM &&
                        w.lights.phase(crossAp, t).color != LightColor::Red)
                        allRed = false;
                }
                const auto& R = sw.riders();
                for (size_t m = 0; m < R.size(); ++m)
                    for (size_t n = m + 1; n < R.size(); ++n) {
                        Contact c;
                        if (obbVsObb(sw.riderObb(R[m]), sw.riderObb(R[n]), c)) overlap = true;
                    }
            }
            ++checked;
            CHECK(tLead > 0.0);
            if (kmh <= 32.0 * s.D / s.L + 1e-9 && kmh >= 20.0 * s.D / s.L - 1e-9) {
                CHECK(std::abs(tLead - tPlayer) <= 0.1);
            } else {
                MESSAGE("玩家 ", kmh, " km/h 超出骑手车速范围：骑手限到 ", s.vLead * 3.6, " km/h，到 P 的时刻差 ",
                        tLead - tPlayer, " s");
            }
            CHECK(allRed);
            CHECK_FALSE(overlap);
            CHECK(sw.riders().empty());  // 走远了、看不到了都消失
            // 路线不碰杂物、路边摊
            for (double lat : s.cols) {
                Obb2 band;
                band.center = s.center + s.dir * s.xP + s.right * lat;
                band.u = s.dir;
                band.v = s.right;
                band.halfU = 30.0;
                band.halfV = 0.35;
                Contact c;
                for (const Body2& b : w.clutter.bodies) CHECK_FALSE(obbVsObb(band, b.obb(), c));
            }
        }
    }
    CHECK(checked > 0);
}

TEST_CASE("骑手群：种子 1–5 每个有灯路口每一侧能不能出（统计，A2 风险 1）") {
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        const World w(seed, false);
        int okMajor = 0, allMajor = 0, okMinor = 0, allMinor = 0;
        for (size_t ai = 0; ai < w.lights.approaches().size(); ++ai) {
            const Approach& a = w.lights.approaches()[ai];
            double crossHalf = 0.0;
            for (int k : w.lights.lights()[static_cast<size_t>(a.light)].approaches) {
                const Approach& o = w.lights.approaches()[static_cast<size_t>(k)];
                if (o.axis != a.axis) crossHalf = o.halfW;
            }
            const bool major = 2.0 * crossHalf >= 13.5;
            for (int side = 0; side < 2; ++side) {
                RiderSwarm sw;
                sw.build(w.city, always(), seed);
                const bool ok = sw.forceSpawn(0.0, w.lights, static_cast<int>(ai), side, 45.0, 25.0 / 3.6, 7, 3, 12345u,
                                              &w.statics, &w.clutter.bodies);
                // forceSpawn 不换边：只有这一侧
                const bool thisSide = ok && sw.swarms().back().side == side;
                (major ? allMajor : allMinor)++;
                if (thisSide) (major ? okMajor : okMinor)++;
            }
        }
        MESSAGE("种子 ", seed, "：横向是大路 ", okMajor, " / ", allMajor, " 能出；横向是小路 ", okMinor, " / ", allMinor,
                " 能出");
        CHECK(okMajor + okMinor > 0);
    }
}

TEST_CASE("骑手群 × 车流：每个有灯路口轮流强制出骑手群，和 40 辆车一起跑 10 分钟——从不重叠、车不卡死（A3）") {
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        World w(seed, true);
        RiderSwarm sw;
        sw.build(w.city, always(), seed);
        const auto app = longApproaches(w);
        REQUIRE_FALSE(app.empty());
        const glm::dvec2 far = w.city.mapMax + glm::dvec2(500.0);  // 「玩家」远在地图外、朝外看：骑手过了 P 就消失
        const glm::dvec2 farFwd(1.0, 0.0);
        const CarTraffic::ExtraGap gap = [&](const Car& c) { return sw.carGap(w.cars, c); };
        std::vector<double> travelled0(w.cars.cars().size(), 0.0);
        int overlaps = 0, spawned = 0, next = 0;
        const int steps = 120 * 600;
        for (int i = 0; i < steps; ++i) {
            const double t = kDt * (i + 1);
            if (i % (120 * 12) == 0) {
                // 每 12 s 在下一个路口强制出一群（不看灯色：两个方向的车都会碰到骑手）
                const int ai = app[static_cast<size_t>(next++ % app.size())];
                if (sw.forceSpawn(t, w.lights, ai, next % 2, 45.0, 25.0 / 3.6, 9, 3, static_cast<std::uint32_t>(i),
                                  &w.statics, &w.clutter.bodies))
                    ++spawned;
            }
            w.cars.step(kDt, t, w.lights, noPlayer(), sw.riders().empty() ? nullptr : &gap);
            sw.step(kDt, noPlayer(), far, farFwd, &w.cars);
            for (const Rider& r : sw.riders())
                for (const Car& c : w.cars.cars()) {
                    Contact ct;
                    if (obbVsObb(sw.riderObb(r), w.cars.carObb(c), ct)) {
                        if (overlaps < 3) {
                            const RiderSwarm::Cross x = sw.cross(w.cars, c, r);
                            const CarPiece& P = w.cars.pieces()[static_cast<size_t>(c.piece)];
                            std::printf("DBG seed %llu step %d: car %d v=%.2f a=%.2f kind=%d s=%.2f/%.2f hit=%.2f | rider %d x=%.2f "
                                        "lat=%.2f v=%.2f hit=%.2f | cross conflict=%d canStop=%d cg=%.2f rg=%.2f depth=%.3f\n",
                                        static_cast<unsigned long long>(seed), i, c.id, c.v, c.accel,
                                        static_cast<int>(P.kind), c.s, P.length, c.hitTimer, r.uid, r.x, r.lat, r.v,
                                        r.hitTimer, x.conflict, x.carCanStop, x.carGap, x.riderGap, ct.depth);
                        }
                        ++overlaps;
                    }
                }
            if (i == 120 * 60) // 1 分钟时记一次，之后每辆车都要再开出一段
                for (size_t k = 0; k < w.cars.cars().size(); ++k) travelled0[k] = w.cars.cars()[k].travelled;
        }
        int stuck = 0;
        for (size_t k = 0; k < w.cars.cars().size(); ++k)
            if (w.cars.cars()[k].travelled - travelled0[k] < 50.0) ++stuck;
        MESSAGE("种子 ", seed, "：强制出了 ", spawned, " 群，车和骑手重叠的步数 ", overlaps, "，9 分钟里开不到 50 m 的车 ",
                stuck, " 辆");
        CHECK(spawned >= 10);
        CHECK(overlaps == 0);
        CHECK(stuck == 0);
    }
}

TEST_CASE("骑手群：骑手遇到停在路线上的玩家，停在 IDM 最小间距附近（A3）") {
    const World w(1, false);
    const auto app = longApproaches(w);
    RiderSwarm sw;
    sw.build(w.city, always(), 1);
    bool ok = false;
    for (int ai : app) {
        if (sw.forceSpawn(0.0, w.lights, ai, 0, 45.0, 25.0 / 3.6, 1, 1, 7u, &w.statics, &w.clutter.bodies)) {
            ok = true;
            break;
        }
    }
    REQUIRE(ok);
    const Swarm s = sw.swarms().back();
    const Rider r0 = sw.riders().front();
    // 玩家停在骑手路线上、离骑手 30 m 的地方（车身横着挡住）
    PlayerView pv;
    pv.box.center = s.center + s.dir * (r0.x + 30.0) + s.right * r0.lat;
    pv.box.u = s.right;
    pv.box.v = s.dir;
    pv.box.halfU = 0.9;
    pv.box.halfV = 0.35;
    pv.vel = {0.0, 0.0};
    for (int i = 0; i < 120 * 15; ++i) sw.step(kDt, pv, s.center, s.dir, nullptr);
    REQUIRE(sw.riders().size() == 1);
    const Rider& r = sw.riders().front();
    const double gap = (pv.box.center - sw.riderPos(r)).x * s.dir.x + (pv.box.center - sw.riderPos(r)).y * s.dir.y -
                       0.5 * sw.params().lengthM - pv.box.halfV;
    CHECK(r.v < 0.05);
    CHECK(gap > 0.5);
    CHECK(gap < 1.6);
}

TEST_CASE("骑手群：被撞的骑手按 brake_max 刹停、停满 hit_stop_s 再走；同一列后面的跟着停、不追尾（A4）") {
    const World w(1, false);
    const auto app = longApproaches(w);
    RiderSwarm sw;
    sw.build(w.city, always(), 1);
    bool ok = false;
    for (int ai : app) {
        if (sw.forceSpawn(0.0, w.lights, ai, 0, 45.0, 25.0 / 3.6, 3, 1, 7u, &w.statics, &w.clutter.bodies)) {
            ok = true;
            break;
        }
    }
    REQUIRE(ok);
    REQUIRE(sw.riders().size() == 3);
    // 先骑 1 s 到稳定车速，再撞领头的（x 最大）
    for (int i = 0; i < 120; ++i) sw.step(kDt, noPlayer(), {0.0, 0.0}, {0.0, -1.0}, nullptr);
    auto leader = [&]() -> const Rider& {
        const Rider* best = &sw.riders().front();
        for (const Rider& r : sw.riders())
            if (r.x > best->x) best = &r;
        return *best;
    };
    const int uid = leader().uid;
    const double v0 = leader().v;
    REQUIRE(v0 > 5.0);
    sw.onHit(uid);
    const double hitStop = sw.params().hitStopS;  // 2 s
    const double bMax = sw.params().brakeMax;     // 5 m/s²
    const int nStop = static_cast<int>(std::lround(hitStop / kDt));
    double minGap = 1e9;
    for (int i = 1; i <= nStop; ++i) {
        sw.step(kDt, noPlayer(), {0.0, 0.0}, {0.0, -1.0}, nullptr);
        const Rider& L = leader();
        REQUIRE(L.uid == uid);
        // 手算：v(t) = max(0, v0 − bMax·t)
        CHECK(L.v == doctest::Approx(std::max(0.0, v0 - bMax * i * kDt)).epsilon(1e-6));
        for (const Rider& a : sw.riders())
            for (const Rider& b : sw.riders())
                if (a.uid != b.uid && b.x > a.x) minGap = std::min(minGap, b.x - a.x - sw.params().lengthM);
    }
    CHECK(leader().v == 0.0);
    CHECK(leader().hitTimer == 0.0);
    CHECK(minGap > 0.0);  // 后面的不追尾
    // 停满 2 s 以后重新起步
    for (int i = 0; i < 60; ++i) sw.step(kDt, noPlayer(), {0.0, 0.0}, {0.0, -1.0}, nullptr);
    CHECK(leader().v > 0.5);
}

TEST_CASE("撞骑手：按 |Δv| 判轻重（手算），汽车照旧按相对速度；撞车锁定中轻碰不还车速（F023）（A4）") {
    const double m = 120.0, M = 120.0, e = 0.2;
    SUBCASE("手算：骑手 25 km/h 横着撞上停着的玩家 → |Δv| = (1 + e)·M/(m + M)·v = 4.17 m/s，滑 1.45 m") {
        const double v = 25.0 / 3.6;
        const glm::dvec2 u2 = Vehicle::impulseResponse({0.0, 0.0}, m, {v, 0.0}, M, {1.0, 0.0}, e);
        CHECK(u2.x == doctest::Approx(0.6 * v));
        CHECK(u2.x == doctest::Approx(4.1667).epsilon(1e-3));
        CHECK(u2.x * u2.x / 12.0 == doctest::Approx(1.447).epsilon(1e-3));
    }
    SUBCASE("手算：玩家 20 km/h、8 km/h 撞上横穿的骑手 → |Δv| 3.33、1.33 m/s") {
        for (double kmh : {20.0, 8.0}) {
            const double v = kmh / 3.6;
            // 玩家沿 −z，骑手沿 +x 横穿；法线从骑手指向玩家 (0, 1)
            const glm::dvec2 u2 = Vehicle::impulseResponse({0.0, -v}, m, {25.0 / 3.6, 0.0}, M, {0.0, 1.0}, e);
            CHECK(std::abs(u2.y - (-v)) == doctest::Approx(0.6 * v));
        }
    }
    VehicleParams p;
    auto runInto = [&](bool byDv) {
        // 玩家 8 km/h 骑向前方 3 m 处横着停的一个骑手（不计切向：骑手不动）
        Vehicle veh;
        veh.overrideSpeed(8.0 / 3.6);
        VehicleControls c;
        c.throttle = true;
        MovingObb r;
        r.box.center = {0.0, -1.45 - 3.0 - 0.35};
        r.box.u = {1.0, 0.0};
        r.box.v = {0.0, 1.0};
        r.box.halfU = 0.9;
        r.box.halfV = 0.35;
        r.vel = {0.0, 0.0};
        r.mass = 120.0;
        r.id = RiderSwarm::kIdBase;
        r.crashByDv = byDv;
        std::vector<MovingObb> mv = {r};
        for (int i = 0; i < 240; ++i) {
            veh.step(c, p, kDt, nullptr, nullptr, &mv);
            if (veh.state().carHitEvent != 0) return veh.state().carHitEvent;
        }
        return 0;
    };
    SUBCASE("8 km/h 蹭上骑手：按 |Δv|（1.33）只算轻碰；同样的碰撞按相对速度（2.22）会算撞车") {
        CHECK(runInto(true) == 1);
        CHECK(runInto(false) == 2);
    }
    SUBCASE("F023：被车从后面撞出去、锁定中又追上前面一个慢一点的东西（轻碰），车速保持 0") {
        Vehicle veh;
        VehicleControls c;
        // 车从后面以 30 km/h 撞上停着的玩家（车头朝 −z）：玩家往 −z 滑出约 9.1 m/s
        MovingObb car;
        car.box.center = {0.0, 0.35 + 2.25 + 0.3};
        car.box.u = {0.0, -1.0};
        car.box.v = {1.0, 0.0};
        car.box.halfU = 2.25;
        car.box.halfV = 1.0;
        car.vel = {0.0, -30.0 / 3.6};
        car.mass = 1200.0;
        car.id = 1;
        // 前方 1 m 有一个往 −z 走 5 m/s 的东西：玩家被撞出约 9.1 m/s、按 6 m/s² 减速，约 0.32 s 后以相对 2.2 m/s
        // 追上它，|Δv| ≈ 0.6 × 2.2 = 1.3 m/s（轻碰）
        MovingObb ahead;
        ahead.box.center = {0.0, -1.45 - 1.0 - 0.9};
        ahead.box.u = {0.0, -1.0};
        ahead.box.v = {1.0, 0.0};
        ahead.box.halfU = 0.9;
        ahead.box.halfV = 0.35;
        ahead.vel = {0.0, -5.0};
        ahead.mass = 120.0;
        ahead.id = RiderSwarm::kIdBase + 1;
        ahead.crashByDv = true;
        bool crashed = false, touched = false;
        for (int i = 0; i < 240 && !touched; ++i) {
            std::vector<MovingObb> mv;
            if (!crashed) mv.push_back(car);
            mv.push_back(ahead);
            veh.step(c, p, kDt, nullptr, nullptr, &mv);
            if (veh.state().hitMover == 1) crashed = true;
            if (crashed && veh.state().hitMover == RiderSwarm::kIdBase + 1) {
                touched = true;
                CHECK(veh.state().carHitEvent == 1);
                CHECK(veh.state().crashTimer > 0.0);
                CHECK(veh.state().speed == 0.0);  // F023：不把速度还给车速
            }
            car.box.center += car.vel * kDt;
            ahead.box.center += ahead.vel * kDt;
        }
        CHECK(crashed);
        CHECK(touched);
    }
}

namespace {
// 路口表（和 RiderSwarm::build 同样的规则）：每个路口每个有路段的来车方向，带「有没有灯」「横路宽不宽」
struct JApproach {
    glm::dvec2 center{0.0}, n{0.0};
    double halfW = 0.0, halfAlong = 0.0;
    bool lit = false;
    glm::dvec2 right() const { return {-n.y, n.x}; }
};
std::vector<JApproach> allApproaches(const World& w) {
    std::vector<JApproach> out;
    for (size_t pi = 0; pi < w.city.points.size(); ++pi) {
        const CityPoint& pt = w.city.points[pi];
        if (pt.kind != CityPoint::Kind::Intersection) continue;
        bool lit = false;
        for (const TrafficLight& L : w.lights.lights()) lit = lit || L.point == static_cast<int>(pi);
        const double hx = 0.5 * lineWidth(w.city.params, pt.gi), hz = 0.5 * lineWidth(w.city.params, pt.gj);
        const struct { glm::dvec2 n; bool exists; } dirs[4] = {
            {{0.0, -1.0}, pt.gj < kLines - 1}, {{0.0, 1.0}, pt.gj > 0},
            {{-1.0, 0.0}, pt.gi < kLines - 1}, {{1.0, 0.0}, pt.gi > 0}};
        for (const auto& d : dirs) {
            if (!d.exists) continue;
            JApproach a;
            a.center = pt.pos;
            a.n = d.n;
            a.halfAlong = d.n.x != 0.0 ? hx : hz;
            a.halfW = d.n.x != 0.0 ? hz : hx;
            a.lit = lit;
            const glm::dvec2 back = pt.pos - d.n * 60.0;  // 往回 60 m 还在地图里（能从 50 m 外骑过来）
            if (back.x > w.city.mapMin.x + 5 && back.x < w.city.mapMax.x - 5 && back.y > w.city.mapMin.y + 5 &&
                back.y < w.city.mapMax.y - 5)
                out.push_back(a);
        }
    }
    return out;
}
Run approachRunJ(RiderSwarm& sw, const World& w, const JApproach& a, double t0, double v) {
    Run r;
    const glm::dvec2 lat = a.right() * (0.5 * a.halfW);
    const int rollsBefore = sw.rolls();
    for (int i = 0; i < 120 * 10; ++i) {
        const double dc = 50.0 - v * kDt * i;
        if (dc < 20.0) break;
        r.pos = a.center - a.n * dc + lat;
        sw.checkTrigger(t0 + kDt * (i + 1), w.lights, r.pos, a.n, v, &w.statics, &w.clutter.bodies);
        if (sw.rolls() > rollsBefore) {
            r.steps = i;
            break;
        }
    }
    r.log = sw.lastTrigger();
    return r;
}
}  // namespace

TEST_CASE("骑手群（D074）：没灯的路口也出（mode 2）；人数和列数按横路宽度") {
    int unlitSpawned = 0, majorSeen = 0, minorSeen = 0;
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        const World w(seed, false);
        for (const JApproach& a : allApproaches(w)) {
            for (int k = 0; k < 4; ++k) {
                RiderSwarm sw;
                sw.build(w.city, always(), seed * 100 + static_cast<std::uint64_t>(k));
                const Run r = approachRunJ(sw, w, a, 3.7 * k, 25.0 / 3.6);
                if (r.log.result != TriggerResult::Spawned) continue;
                const Swarm& s = sw.swarms().back();
                CHECK(s.mode == (a.lit ? s.mode : 2));
                if (!a.lit) {
                    ++unlitSpawned;
                    CHECK(s.light == -1);
                    CHECK(s.approach == -1);
                }
                const bool major = 2.0 * a.halfAlong >= w.city.params.majorW - 0.5;
                const int n = static_cast<int>(sw.riders().size());
                if (major) {
                    ++majorSeen;
                    CHECK(n >= 5);
                    CHECK(n <= 9);
                    CHECK(s.cols.size() <= 3u);
                } else {
                    ++minorSeen;
                    CHECK(n >= 2);
                    CHECK(n <= 4);
                    CHECK(s.cols.size() <= 2u);
                }
            }
        }
    }
    MESSAGE("没灯的路口出了 ", unlitSpawned, " 群；横路是大路的 ", majorSeen, " 群、小路的 ", minorSeen, " 群");
    CHECK(unlitSpawned > 0);
    CHECK(majorSeen > 0);
    CHECK(minorSeen > 0);
}

TEST_CASE("骑手群（D074）：默认参数下每路过一个路口出群的比例（统计，Q49）") {
    // 种子 1–5，每个路口每个来车方向（能从 50 m 外骑过来的）× 24 个到达时刻，25 km/h，每次新开一个 RiderSwarm（不算冷却）
    int tally[10] = {0};
    int total = 0, lit = 0, litSpawned = 0, modes[3] = {0, 0, 0};
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        const World w(seed, false);
        for (const JApproach& a : allApproaches(w)) {
            for (int k = 0; k < 24; ++k) {
                RiderSwarm sw;
                sw.build(w.city, SwarmParams{}, seed * 1000 + static_cast<std::uint64_t>(total));
                const Run r = approachRunJ(sw, w, a, 3.7 * k, 25.0 / 3.6);
                tally[static_cast<int>(r.log.result)]++;
                ++total;
                if (a.lit) ++lit;
                if (r.log.result == TriggerResult::Spawned) {
                    ++modes[sw.swarms().back().mode];
                    if (a.lit) ++litSpawned;
                }
            }
        }
    }
    const auto pct = [&](int n) { return 100.0 * n / std::max(1, total); };
    MESSAGE("共 ", total, " 次（有灯 ", lit, "）：出了 ", pct(tally[1]), "%（闯红灯 ", modes[0], "、按灯横穿 ", modes[1],
            "、无灯 ", modes[2], "）；骰子没中 ", pct(tally[3]), "%；没有路线 ", pct(tally[9]), "%；灯不够 ", pct(tally[8]),
            "%；车头偏 ", pct(tally[7]), "%");
    CHECK(tally[static_cast<int>(TriggerResult::NotGreen)] == 0);  // D074 以后不再因为红灯不出
    CHECK(pct(tally[1]) > 20.0);  // D075：prob 0.35 → 14.4%；D076 路线只查实际要占的那段 → 23.1%
}

TEST_CASE("骑手群（D076）：离地图边近的路口也能出；路线被截短时骑到终点就消失，一路不碰楼和墙") {
    // D076 之前要求「生成点往后 40 m 到过 P 120 m」整段都空，离地图边墙不到约 120 m 的路口两侧都出不了。
    // 现在前方有障碍就把路线终点 xEnd 截在障碍前（至少 P 后 despawnAfterM）。
    // 玩家放在路线终点再往前 50 m、回头看着骑手（骑手一直在画面里，不会因为「看不到」提前消失），
    // 这样骑手一定骑到 xEnd 才消失；每一步检查骑手的碰撞盒不碰任何楼、墙、灯杆、路边摊
    int spawned = 0, clipped = 0, overlaps = 0, reachedEnd = 0;
    double minEndPast = 1e9;
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
        const World w(seed, false);
        for (const JApproach& a : allApproaches(w)) {
            RiderSwarm sw;
            sw.build(w.city, always(), seed * 100);
            const Run r = approachRunJ(sw, w, a, 0.0, 25.0 / 3.6);
            if (r.log.result != TriggerResult::Spawned) continue;
            ++spawned;
            const Swarm s = sw.swarms().back();
            const SwarmParams& p = sw.params();
            CHECK(s.xEnd >= s.xP + p.despawnAfterM - 1e-9);
            CHECK(s.xEnd <= s.xP + p.despawnHardM + 1e-9);
            minEndPast = std::min(minEndPast, s.xEnd - s.xP);
            if (s.xEnd > s.xP + p.despawnHardM - 1e-6) continue;
            ++clipped;
            const glm::dvec2 eye = s.center + s.dir * (s.xEnd + 50.0) + s.right * s.cols[0];
            double maxX = -1e9;
            for (int i = 0; i < 120 * 40 && !sw.riders().empty(); ++i) {
                sw.step(kDt, noPlayer(), eye, -s.dir, nullptr);
                for (const Rider& rd : sw.riders()) {
                    maxX = std::max(maxX, rd.x);
                    const Obb2 o = sw.riderObb(rd);
                    Contact c;
                    for (const Aabb2& b : w.statics)
                        if (obbVsAabb(o, b, c)) ++overlaps;
                }
            }
            CHECK(sw.riders().empty());
            if (maxX > s.xEnd - 1.0) ++reachedEnd;
        }
    }
    MESSAGE("出了 ", spawned, " 群，其中路线被截短 ", clipped, " 群（骑到终点的 ", reachedEnd, "）；终点离 P 最近 ",
            minEndPast, " m；骑手碰楼 / 墙 ", overlaps, " 次");
    CHECK(clipped > 0);
    CHECK(reachedEnd == clipped);
    CHECK(overlaps == 0);
}
