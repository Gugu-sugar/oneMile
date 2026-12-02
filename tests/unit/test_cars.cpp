#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

#include "ride/cars.h"
#include "ride/city_gen.h"
#include "ride/traffic.h"

using namespace ride;

namespace {
constexpr double kDt = 1.0 / 120.0;

struct World {
    CityLayout city;
    TrafficLights lights;
    CarTraffic cars;
    World(std::uint64_t seed, CarParams cp = {}) {
        city = generateCity(CityParams{}, seed);
        lights = TrafficLights::build(city, TrafficParams{}, seed);
        cars.build(city, lights, cp, seed, city.spawn);
    }
};

PlayerView noPlayer() {
    PlayerView pv;
    pv.present = false;
    return pv;
}
}  // namespace

TEST_CASE("车流：车道图（只在大路、不左转、每条车道都有去路）（A1）") {
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const World w(seed);
        const auto& P = w.cars.pieces();
        int lanes = 0, straight = 0, right = 0, left = 0;
        for (const CarPiece& p : P) {
            if (p.isLane()) {
                ++lanes;
                CHECK_FALSE(p.outs.empty());
                continue;
            }
            const CityPoint& j = w.city.points[static_cast<size_t>(p.junction)];
            const bool mm = lineClass(j.gi) == RoadClass::Major && lineClass(j.gj) == RoadClass::Major;
            const bool corner = (j.gi == 0 || j.gi == kLines - 1) && (j.gj == 0 || j.gj == kLines - 1);
            if (p.kind == CarPiece::Kind::Straight) ++straight;
            if (p.kind == CarPiece::Kind::Right) {
                ++right;
                CHECK(mm);  // 大路 × 小路不拐弯
            }
            if (p.kind == CarPiece::Kind::Left) {
                ++left;
                CHECK(corner);  // 只有四角的 L 形弯左转
            }
            // 连接段两端和两条车道首尾相接
            CHECK(glm::length(p.pos(0.0) - P[static_cast<size_t>(p.from)].b) < 1e-9);
            CHECK(glm::length(p.pos(p.length) - P[static_cast<size_t>(p.to)].a) < 1e-9);
            // 弯道的朝向：起点沿进来的车道、终点沿出去的车道
            CHECK(glm::dot(p.dir(0.0), P[static_cast<size_t>(p.from)].dir(0.0)) == doctest::Approx(1.0));
            CHECK(glm::dot(p.dir(p.length), P[static_cast<size_t>(p.to)].dir(0.0)) == doctest::Approx(1.0));
        }
        // 大路：横竖各 3 条 × 6 段 × 2 个方向 = 72 条车道
        CHECK(lanes == 72);
        CHECK(left == 4);  // 四个角各一个（另一个方向在角上是右转）
        if (seed == 1) MESSAGE("车道 ", lanes, "，直行连接 ", straight, "，右转 ", right, "，左转 ", left, "，车 ", w.cars.cars().size(), " 辆");
        CHECK(w.cars.cars().size() == 40);
    }
}

TEST_CASE("车流：右转半径 4.5 m、四角左转 9.5 m（手算）（A1）") {
    const World w(1);
    for (const CarPiece& p : w.cars.pieces()) {
        if (p.kind == CarPiece::Kind::Right) CHECK(p.radius == doctest::Approx(7.0 - 2.5));
        if (p.kind == CarPiece::Kind::Left) CHECK(p.radius == doctest::Approx(7.0 + 2.5));
        if (p.radius > 0) CHECK(std::abs(p.sweep) == doctest::Approx(3.14159265358979 / 2));
    }
}

TEST_CASE("IDM：跟一个静止障碍，停在 s0 处，不越过、不来回晃，加速度在限幅内（A4）") {
    const CarParams p;
    // 一维：车从 30 km/h、离障碍 80 m 开始
    double x = 0.0, v = 30.0 / 3.6;
    const double obstacle = 80.0;
    double minGap = 1e9;
    bool decreasing = false, wiggle = false;
    double prevV = v;
    for (int i = 0; i < 120 * 60; ++i) {
        double a = idmAccel(v, 30.0 / 3.6, obstacle - x, v - 0.0, p);
        a = std::clamp(a, -p.brakeMax, p.aMax);
        v = std::max(0.0, v + a * kDt);
        x += v * kDt;
        minGap = std::min(minGap, obstacle - x);
        if (v < prevV - 1e-9) decreasing = true;
        if (decreasing && v > prevV + 1e-9) wiggle = true;  // 开始减速后又加速 = 来回晃
        prevV = v;
    }
    MESSAGE("停下时离障碍 ", obstacle - x, " m（s0 = ", p.s0, "）");
    CHECK(obstacle - x == doctest::Approx(p.s0).epsilon(0.05));
    CHECK(minGap > p.s0 * 0.9);
    CHECK_FALSE(wiggle);
    // 手算：没有障碍、v = 0 时以 aMax 起步；v = v0 时自由项为 0
    CHECK(idmAccel(0.0, 8.0, 1e300, 0.0, p) == doctest::Approx(p.aMax));
    CHECK(idmAccel(8.0, 8.0, 1e300, 0.0, p) == doctest::Approx(0.0));
    // 跟一辆同速的前车：间距等于 s0 + v·T 时，交互项 = 1，加速度 = −aMax·(v/v0)⁴ + … 刚好 −aMax·0 = 只剩自由项减 1
    const double vv = 6.0;
    CHECK(idmAccel(vv, 1e9, p.s0 + vv * p.timeGap, 0.0, p) == doctest::Approx(0.0).epsilon(1e-9));
}

TEST_CASE("车流：没有玩家时跑 10 分钟——不追尾、路口不叠车、守红灯、不堵死（A2、A3）") {
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        World w(seed);
        const auto& P = w.cars.pieces();
        const PlayerView none = noPlayer();
        int overlaps = 0, junctionMix = 0, redRuns = 0, yellowGo = 0, yellowGoRed = 0;
        std::map<int, double> moved60;  // 最后 60 秒每辆车开了多远
        std::vector<double> before(w.cars.cars().size());
        const int steps = 120 * 600;
        for (int i = 1; i <= steps; ++i) {
            // 记下每辆车这一步之前在哪条车道、停止线前还是后
            struct Prev { int piece; double front; };
            std::vector<Prev> prev;
            for (const Car& c : w.cars.cars()) prev.push_back({c.piece, c.s + 0.5 * w.cars.params().lengthM});
            if (i == steps - 120 * 60)
                for (const Car& c : w.cars.cars()) before[static_cast<size_t>(c.id)] = c.travelled;
            const double t = i * kDt;
            w.cars.step(kDt, t, w.lights, none);
            const auto& cs = w.cars.cars();
            // 红灯越线：前保险杠这一步越过停止线，且这一步是红灯、黄灯时没有决定「过」
            for (const Car& c : cs) {
                const Prev& pr = prev[static_cast<size_t>(c.id)];
                const CarPiece& L = P[static_cast<size_t>(pr.piece)];
                if (!L.isLane() || L.approach < 0) continue;
                const double frontNow = c.piece == pr.piece ? c.s + 0.5 * w.cars.params().lengthM : L.length + 1.0;
                const bool crossed = pr.front <= L.stopS && frontNow > L.stopS;
                const LightColor col = w.lights.phase(L.approach, t).color;
                if (crossed && col == LightColor::Yellow && c.yellow == 2) ++yellowGo;
                if (crossed && col == LightColor::Red && c.yellow == 2) ++yellowGoRed;  // 黄灯决定过、越线时已经变红（单独列出，A3）
                if (crossed && col == LightColor::Red && c.yellow != 2)

                {
                    ++redRuns;
                    MESSAGE("闯红灯：种子 ", seed, " 第 ", i, " 步，车 ", c.id, "，车速 ", c.v, "，yellow ", c.yellow, "，前保险杠 ", pr.front, " → ", frontNow, "，停止线 ", L.stopS, "，剩 ", w.lights.phase(L.approach, t).remain);
                }
            }
            // 每 10 步查一次：两车的碰撞盒不相交；同一个路口里不同时有两个方向的车
            if (i % 10 == 0) {
                for (size_t a = 0; a < cs.size(); ++a)
                    for (size_t b = a + 1; b < cs.size(); ++b) {
                        Contact ct;
                        if (obbVsObb(w.cars.carObb(cs[a]), w.cars.carObb(cs[b]), ct)) ++overlaps;
                    }
                for (const Car& c : cs) {
                    const CarPiece& Pc = P[static_cast<size_t>(c.piece)];
                    if (!Pc.isLane() && !Pc.corner && w.cars.junctionBusy(Pc.junction, Pc.axis, c.id)) ++junctionMix;  // 四角的弯不算（路线不相交）
                }
            }
        }
        int stuck = 0;
        double minMoved = 1e9;
        for (const Car& c : w.cars.cars()) {
            const double m = c.travelled - before[static_cast<size_t>(c.id)];
            minMoved = std::min(minMoved, m);
            if (m < 20.0) ++stuck;
        }
        MESSAGE("种子 ", seed, "：碰撞盒相交 ", overlaps, " 次，路口里两个方向同时有车 ", junctionMix, " 次，闯红灯 ", redRuns,
                " 次（另有黄灯决定过的 ", yellowGo, " 次，其中越线时已变红 ", yellowGoRed, " 次），最后 60 秒开得最少的车 ", minMoved, " m");
        CHECK(overlaps == 0);
        CHECK(junctionMix == 0);
        CHECK(redRuns == 0);
        CHECK(stuck == 0);
    }
}

TEST_CASE("车流：同一种子两次跑出来一模一样；挡在路上的玩家会让车停下（A1、A6）") {
    World a(3), b(3);
    for (int i = 1; i <= 120 * 30; ++i) {
        a.cars.step(kDt, i * kDt, a.lights, noPlayer());
        b.cars.step(kDt, i * kDt, b.lights, noPlayer());
    }
    CHECK(a.cars.hash() == b.cars.hash());

    // 在某辆车前方 25 m 的车道上放一个不动的玩家：车要停在玩家后面 s0 左右，不撞上去
    World w(2);
    const Car& c0 = w.cars.cars()[0];
    const CarPiece& L = w.cars.pieces()[static_cast<size_t>(c0.piece)];
    PlayerView pl;
    const double sAhead = std::min(L.length - 1.0, c0.s + 0.5 * w.cars.params().lengthM + 25.0);
    pl.box.center = L.pos(sAhead);
    pl.box.u = L.dir(0.0);
    pl.box.v = glm::dvec2(-pl.box.u.y, pl.box.u.x);
    pl.box.halfU = 0.9;
    pl.box.halfV = 0.35;
    double minGap = 1e9;
    for (int i = 1; i <= 120 * 15; ++i) {
        w.cars.step(kDt, i * kDt, w.lights, pl);
        const Car& c = w.cars.cars()[0];
        Contact ct;
        CHECK_FALSE(obbVsObb(w.cars.carObb(c), pl.box, ct));
        if (c.piece == c0.piece) minGap = std::min(minGap, (sAhead - 0.9) - (c.s + 0.5 * w.cars.params().lengthM));
    }
    MESSAGE("车停在玩家后面 ", minGap, " m");
    CHECK(w.cars.cars()[0].v < 0.05);
    CHECK(minGap > 0.5);
}
