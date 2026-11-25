#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

#include "game/order.h"
#include "ride/city_gen.h"

using namespace game;

namespace {

// 手搭的 3 × 3 路网：路口 (i, j) 在 (100·i, 100·j)，编号 j·3 + i；路宽 10 m，路口方块半宽 5 m。
// 俯视时 +X 向右、+Z 向下；航向 0 车头朝 -Z（「北」），航向 π/2 朝 -X（「西」，左）
RoadGraph grid3() {
    RoadGraph g;
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 3; ++i) {
            g.nodes.emplace_back(100.0 * i, 100.0 * j);
            g.nodeHalf.emplace_back(5.0, 5.0);
        }
    g.adj.resize(9);
    auto add = [&](int a, int b) {
        RoadGraph::Seg s;
        s.a = a;
        s.b = b;
        s.pa = g.nodes[static_cast<size_t>(a)];
        s.pb = g.nodes[static_cast<size_t>(b)];
        s.len = glm::length(s.pb - s.pa);
        s.width = 10.0;
        s.dir = (s.pb - s.pa) / s.len;
        const int idx = static_cast<int>(g.segs.size());
        g.segs.push_back(s);
        g.adj[static_cast<size_t>(a)].push_back({b, idx, s.len});
        g.adj[static_cast<size_t>(b)].push_back({a, idx, s.len});
    };
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 2; ++i) add(j * 3 + i, j * 3 + i + 1);  // 横向路段 0..5
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 3; ++i) add(j * 3 + i, (j + 1) * 3 + i);  // 竖向路段 6..11
    return g;
}
int segBetween(const RoadGraph& g, int a, int b) {
    for (const auto& e : g.adj[static_cast<size_t>(a)])
        if (e.to == b) return e.seg;
    return -1;
}
constexpr double kNorth = 0.0;                  // 朝 -Z
constexpr double kSouth = 3.14159265358979;     // 朝 +Z
constexpr double kEast = -1.5707963267948966;   // 朝 +X

}  // namespace

TEST_CASE("转向分类：车头朝北时西边是左") {
    const NavParams p;
    const glm::dvec2 north(0, -1), south(0, 1), east(1, 0), west(-1, 0);
    CHECK(classifyTurn(north, west, p) == Turn::Left);
    CHECK(classifyTurn(north, east, p) == Turn::Right);
    CHECK(classifyTurn(north, north, p) == Turn::Straight);
    CHECK(classifyTurn(north, south, p) == Turn::UTurn);
    CHECK(classifyTurn(east, north, p) == Turn::Left);  // 朝东时北边是左
    // 航向和方向互换
    CHECK(glm::length(headingDir(kNorth) - north) < 1e-12);
    CHECK(glm::length(headingDir(kEast) - east) < 1e-12);
    CHECK(std::abs(dirHeading(west) - 1.5707963267948966) < 1e-12);
}

TEST_CASE("距离场：手算 3 × 3 路网") {
    const RoadGraph g = grid3();
    // 目的地在路口 0 → 1 的路段上，离 0 号 30 m
    RoadPos d;
    d.seg = segBetween(g, 0, 1);
    d.t = 30.0;
    const DistanceField df(g, d);
    CHECK(df.at(0) == doctest::Approx(30.0));
    CHECK(df.at(1) == doctest::Approx(70.0));
    CHECK(df.at(2) == doctest::Approx(170.0));
    CHECK(df.at(3) == doctest::Approx(130.0));  // 3 → 0 → X
    CHECK(df.at(4) == doctest::Approx(170.0));  // 4 → 1 → X
    CHECK(df.at(8) == doctest::Approx(370.0));  // 8 → 5 → 2 → 1 → X 或 8 → 7 → 4 → 1 → X
    // 同一路段上直接算
    RoadPos p = d;
    p.t = 80.0;
    CHECK(df.from(g, p) == doctest::Approx(50.0));
}

TEST_CASE("导航：下一个该转的路口和转向") {
    const RoadGraph g = grid3();
    RoadPos d;
    d.seg = segBetween(g, 0, 1);  // 目的地在最北一排（z = 0）的 0 → 1 路段，离 0 号 30 m（x = 30）
    d.t = 30.0;
    const DistanceField df(g, d);
    const NavParams np;

    SUBCASE("在 3 → 0 路段上朝北：到 0 号路口右转（朝东），离路口 60 m") {
        const NavInfo n = navigate(g, df, np, {0.0, 60.0}, kNorth);
        CHECK(n.turn == Turn::Right);
        CHECK(n.turnDist == doctest::Approx(60.0));
        CHECK(n.remain == doctest::Approx(90.0));
    }
    SUBCASE("在 6 → 3 路段上朝北：路口 3 直行跳过，到 0 号右转") {
        const NavInfo n = navigate(g, df, np, {0.0, 160.0}, kNorth);
        CHECK(n.turn == Turn::Right);
        CHECK(n.turnDist == doctest::Approx(160.0));
        CHECK(n.remain == doctest::Approx(190.0));
        // 路线：车 → 3 → 0 → 目的地
        REQUIRE(n.route.size() == 4);
        CHECK(glm::length(n.route[1] - g.nodes[3]) < 1e-9);
        CHECK(glm::length(n.route[2] - g.nodes[0]) < 1e-9);
    }
    SUBCASE("在 4 → 1 路段上朝北：到 1 号左转（朝西）") {
        const NavInfo n = navigate(g, df, np, {100.0, 50.0}, kNorth);
        CHECK(n.turn == Turn::Left);
        CHECK(n.turnDist == doctest::Approx(50.0));
        CHECK(n.remain == doctest::Approx(120.0));
    }
    SUBCASE("已经在目的地路段上、朝着它开：显示目的地和距离") {
        const NavInfo n = navigate(g, df, np, {80.0, 0.0}, 1.5707963267948966);  // 朝西
        CHECK(n.turn == Turn::Arrive);
        CHECK(n.turnDist == doctest::Approx(50.0));
    }
    SUBCASE("目的地就在车后 5 m：掉头") {
        const NavInfo n = navigate(g, df, np, {35.0, 0.0}, kEast);
        CHECK(n.turn == Turn::UTurn);
        CHECK(n.remain == doctest::Approx(5.0));
    }
    SUBCASE("在路口方块里：按车头方向判断出口") {
        const NavInfo n = navigate(g, df, np, {0.0, 102.0}, kNorth);  // 在 3 号路口里，朝北
        CHECK(n.turn == Turn::Right);  // 直行穿过 3、到 0 号右转
        CHECK(n.turnDist == doctest::Approx(102.0));
        const NavInfo w = navigate(g, df, np, {100.0, 100.0}, 1.5707963267948966);  // 在 4 号路口里朝西
        // 4 → 1 → X = 170，4 → 3 → 0 → X = 230：最近的是往北（右转）
        CHECK(w.turn == Turn::Right);
        CHECK(w.turnDist == doctest::Approx(0.0));
    }
}

TEST_CASE("剩余距离穿过路口时连续（路段 ↔ 路口方块）") {
    const RoadGraph g = grid3();
    RoadPos d;
    d.seg = segBetween(g, 0, 1);
    d.t = 30.0;
    const DistanceField df(g, d);
    const NavParams np;
    // 沿 x = 2（偏离中线 2 m，像在车道上）朝北，从 z = 120 骑到 z = 80，穿过 3 号路口（z 95..105）
    double prev = navigate(g, df, np, {2.0, 120.0}, kNorth).remain;
    for (double z = 119.9; z >= 80.0; z -= 0.1) {
        const double r = navigate(g, df, np, {2.0, z}, kNorth).remain;
        CHECK(prev - r == doctest::Approx(0.1).epsilon(0.02));  // 每走 0.1 m 少 0.1 m，没有跳变
        prev = r;
    }
}

TEST_CASE("掉头惩罚：路段中点附近箭头不来回跳") {
    const RoadGraph g = grid3();
    // 目的地在 6 → 7（最南一排），车在 3 → 4 路段（z = 100）上朝东。往东走（4 → 7）和往西走（3 → 6）一样远
    RoadPos d;
    d.seg = segBetween(g, 6, 7);
    d.t = 50.0;
    const DistanceField df(g, d);
    const NavParams np;
    for (double x = 40.0; x <= 60.0; x += 1.0) {
        const NavInfo n = navigate(g, df, np, {x, 100.0}, kEast);
        CHECK(n.turn != Turn::UTurn);
    }
    // 不加惩罚时，中点西边会报掉头
    NavParams none;
    none.uturnPenalty = 0.0;
    CHECK(navigate(g, df, none, {45.0, 100.0}, kEast).turn == Turn::UTurn);
}

TEST_CASE("偏离路线：车走到哪，剩余距离就从哪算") {
    const RoadGraph g = grid3();
    RoadPos d;
    d.seg = segBetween(g, 0, 1);
    d.t = 30.0;
    const DistanceField df(g, d);
    const NavParams np;
    // 本该在 3 号路口直行，却右转去了 3 → 4（朝东）
    // 刚拐过去 30 m：回头（30 + 130 + 惩罚 30 = 190）比往前绕（70 + 170 = 240）近 → 掉头
    const NavInfo back = navigate(g, df, np, {30.0, 100.0}, kEast);
    CHECK(back.turn == Turn::UTurn);
    CHECK(back.remain == doctest::Approx(160.0));
    // 已经骑出 70 m：往前到 4 号左转更近（30 + 170 = 200 < 70 + 130 + 30）
    const NavInfo n = navigate(g, df, np, {70.0, 100.0}, kEast);
    CHECK(n.turn == Turn::Left);
    CHECK(n.turnDist == doctest::Approx(30.0));
    CHECK(n.remain == doctest::Approx(200.0));
}

TEST_CASE("城市路网：49 个路口、84 段路，路线沿真实路段") {
    const ride::CityParams cp;
    const ride::CityLayout L = ride::generateCity(cp, 1);
    const RoadGraph g = buildRoadGraph(L);
    CHECK(g.nodes.size() == 49);
    CHECK(g.segs.size() == 84);
    const auto spots = orderSpots(g, SpotParams{});
    CHECK(spots.size() > 300);
    // 候选点都在车道上：离中线 = 路宽/2 − 1.5
    for (const auto& s : spots) CHECK(std::abs(std::abs(s.pos.lateral) - (g.segs[static_cast<size_t>(s.pos.seg)].width * 0.5 - 1.5)) < 1e-9);

    // 路线上相邻两个路口一定有路段相连
    const DistanceField df(g, spots[123].pos);
    const NavInfo n = navigate(g, df, NavParams{}, spots[7].world, spots[7].heading);
    REQUIRE(n.route.size() >= 3);
    for (size_t i = 1; i + 2 < n.route.size(); ++i) {
        int a = -1, b = -1;
        for (size_t k = 0; k < g.nodes.size(); ++k) {
            if (glm::length(g.nodes[k] - n.route[i]) < 1e-9) a = static_cast<int>(k);
            if (glm::length(g.nodes[k] - n.route[i + 1]) < 1e-9) b = static_cast<int>(k);
        }
        REQUIRE(a >= 0);
        REQUIRE(b >= 0);
        CHECK(segBetween(g, a, b) >= 0);
    }
}

TEST_CASE("候选点避开被挡住的位置") {
    const RoadGraph g = buildRoadGraph(ride::generateCity(ride::CityParams{}, 1));
    const auto spots = orderSpots(g, SpotParams{}, [](const glm::dvec2& p) { return p.x > 0.0; });
    REQUIRE(!spots.empty());
    for (const auto& s : spots) CHECK(s.world.x <= 0.0);
}

TEST_CASE("抽订单：10 个种子的路线都在 600–800 m，同种子结果相同") {
    const OrderParams op;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const RoadGraph g = buildRoadGraph(ride::generateCity(ride::CityParams{}, seed));
        const auto spots = orderSpots(g, SpotParams{});
        OrderPicker a(seed), b(seed);
        OrderPlan pa, pb;
        REQUIRE(a.pickFirst(g, spots, op, pa));
        REQUIRE(b.pickFirst(g, spots, op, pb));
        CHECK(pa.routeM >= op.distMin);
        CHECK(pa.routeM <= op.distMax);
        CHECK(pa.limitS == doctest::Approx(pa.routeM / (25.0 / 3.6) * 1.6));
        CHECK(pa.start.world == pb.start.world);
        CHECK(pa.dest.world == pb.dest.world);
        // 路线长度和从起点导航算出来的一致
        const NavInfo n = navigate(g, DistanceField(g, pa.dest.pos), NavParams{}, pa.start.world, pa.start.heading);
        CHECK(n.remain == doctest::Approx(pa.routeM));
        CHECK(n.turn != Turn::UTurn);  // 第一单开局不用掉头
        // 下一单从目的地出发：能抽到，且同种子相同
        OrderPlan na, nb;
        REQUIRE(a.pickNext(g, spots, op, pa.dest.world, pa.dest.heading, na));
        REQUIRE(b.pickNext(g, spots, op, pb.dest.world, pb.dest.heading, nb));
        CHECK(na.dest.world == nb.dest.world);
        CHECK(na.routeM > 0);
    }
}

TEST_CASE("下一单够不着下限时，从最远的一档里抽") {
    const RoadGraph g = buildRoadGraph(ride::generateCity(ride::CityParams{}, 1));
    const auto spots = orderSpots(g, SpotParams{});
    OrderParams op;
    op.distMin = 5000.0;  // 地图里不可能有这么远的路线
    op.distMax = 6000.0;
    OrderPicker pk(1);
    OrderPlan plan;
    REQUIRE(pk.pickNext(g, spots, op, {0.0, 0.0}, 0.0, plan));
    // 最远的 20% 里：至少比所有候选点的中位数远
    std::vector<double> d;
    for (const auto& s : spots) d.push_back(navigate(g, DistanceField(g, s.pos), NavParams{}, {0.0, 0.0}, 0.0).remain);
    std::sort(d.begin(), d.end());
    CHECK(plan.routeM >= d[d.size() / 2]);
}
