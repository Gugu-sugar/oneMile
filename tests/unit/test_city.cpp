#include <doctest/doctest.h>

#include <cmath>
#include <queue>
#include <set>
#include <sstream>

#include "core/replay.h"
#include "core/rng.h"
#include "ride/city_gen.h"

using namespace ride;

namespace {

// 两个矩形是否有正面积的重叠（只碰到边不算）
bool overlaps(const Rect2& a, const Rect2& b, double eps = 1e-9) {
    return a.min.x < b.max.x - eps && b.min.x < a.max.x - eps && a.min.y < b.max.y - eps && b.min.y < a.max.y - eps;
}

// 一段路占的整个矩形：中线两端（路口中心）之间，两侧各半个路宽。包括两端的路口方块
Rect2 roadRect(const CityRoad& r) {
    const double hw = r.width * 0.5;
    Rect2 q;
    q.min = glm::min(r.a, r.b) - glm::dvec2(r.vertical ? hw : 0.0, r.vertical ? 0.0 : hw);
    q.max = glm::max(r.a, r.b) + glm::dvec2(r.vertical ? hw : 0.0, r.vertical ? 0.0 : hw);
    return q;
}

}  // namespace

TEST_CASE("PCG32：和参考实现的已知序列一致") {
    // pcg32-demo（pcg-random.org 的 C 参考实现）用 initstate = 42、initseq = 54 的前 6 个输出
    core::Pcg32 r(42, 54);
    const std::uint32_t expect[] = {0xa15c02b7u, 0x7b47f409u, 0xba1d3330u, 0x83d2f293u, 0xbfa4784bu, 0xcbed606eu};
    for (std::uint32_t e : expect) CHECK(r.next() == e);
}

TEST_CASE("PCG32：浮点和整数映射在范围内，且同种子可复现") {
    core::Pcg32 a(7), b(7);
    bool sawLo = false, sawHi = false;
    for (int i = 0; i < 10000; ++i) {
        const double u = a.uniform();
        CHECK(u >= 0.0);
        CHECK(u < 1.0);
        CHECK(u == b.uniform());
        const int k = a.intRange(2, 3);
        CHECK(k == b.intRange(2, 3));
        CHECK((k == 2 || k == 3));
        sawLo |= k == 2;
        sawHi |= k == 3;
    }
    CHECK(sawLo);
    CHECK(sawHi);
}

TEST_CASE("城市：同一种子布局相同，不同种子不同（A1）") {
    const CityParams p;
    CHECK(generateCity(p, 1).hash() == generateCity(p, 1).hash());
    CHECK(generateCity(p, 12345).hash() == generateCity(p, 12345).hash());
    std::set<std::uint64_t> hashes;
    for (std::uint64_t s = 1; s <= 20; ++s) hashes.insert(generateCity(p, s).hash());
    CHECK(hashes.size() == 20);
}

TEST_CASE("城市：6 × 6 街区、约 450 m、大路小路两级（A2）") {
    const CityLayout L = generateCity(CityParams{}, 1);
    int intersections = 0;
    for (const auto& pt : L.points) intersections += pt.kind == CityPoint::Kind::Intersection;
    CHECK(intersections == kLines * kLines);
    CHECK(L.roads.size() == static_cast<size_t>(2 * kLines * (kLines - 1)));
    const glm::dvec2 size = L.mapMax - L.mapMin;
    CHECK(size.x == doctest::Approx(446.0));  // 3 × 14 + 4 × 8 + 6 × 62（D045 小路加宽到 8 m）
    CHECK(size.y == doctest::Approx(446.0));
    int majors = 0;
    for (int i = 0; i < kLines; ++i) majors += lineClass(i) == RoadClass::Major;
    CHECK(majors == 3);
    CHECK(lineClass(0) == RoadClass::Major);
    CHECK(lineClass(3) == RoadClass::Major);
    CHECK(lineClass(6) == RoadClass::Major);
    for (const auto& r : L.roads) CHECK(r.width == doctest::Approx(r.cls == RoadClass::Major ? 14.0 : 8.0));
}

TEST_CASE("城市：从任一路口出发 BFS 能到达全部路口（A2）") {
    const CityLayout L = generateCity(CityParams{}, 3);
    const int n = kLines * kLines;
    for (int start : {0, 24, 48}) {
        std::vector<bool> seen(n, false);
        std::queue<int> q;
        q.push(start);
        seen[start] = true;
        int reached = 1;
        while (!q.empty()) {
            const int u = q.front();
            q.pop();
            for (int ri : L.points[u].roads) {
                const CityRoad& r = L.roads[ri];
                const int v = r.from == u ? r.to : r.from;
                if (!seen[v]) {
                    seen[v] = true;
                    ++reached;
                    q.push(v);
                }
            }
        }
        CHECK(reached == n);
    }
}

TEST_CASE("城市：楼房不压路、不压人行道、互不重叠，数量和尺寸在范围内（A2）") {
    for (std::uint64_t seed : {1ull, 2ull, 99ull, 2026ull}) {
        CAPTURE(seed);
        const CityParams p;
        const CityLayout L = generateCity(p, seed);
        // 每个街区 4–9 个地块，空地块约 10%
        CHECK(L.volumes.size() >= 36u * 4u / 2u);
        CHECK(L.volumes.size() <= 36u * 9u);
        std::vector<Rect2> roads, sidewalks;
        for (const auto& r : L.roads) roads.push_back(roadRect(r));
        for (const auto& a : L.areas)
            if (a.kind == CityArea::Kind::Sidewalk) sidewalks.push_back(boundsOf(a.poly));
        CHECK(sidewalks.size() == 36u * 4u);
        std::vector<Rect2> fp;
        for (const auto& v : L.volumes) {
            const Rect2 b = boundsOf(v.footprint);
            CHECK(v.height >= p.heightMin);
            CHECK(v.height <= p.heightMax);
            CHECK(b.size().x >= 5.0);  // 最窄的地块约 56 / 3 × 0.85 ≈ 15.9 m，两边各缩进最多 3 m
            CHECK(b.size().y >= 5.0);
            for (const auto& r : roads) CHECK_FALSE(overlaps(b, r));
            for (const auto& s : sidewalks) CHECK_FALSE(overlaps(b, s));
            fp.push_back(b);
        }
        for (size_t i = 0; i < fp.size(); ++i)
            for (size_t j = i + 1; j < fp.size(); ++j) CHECK_FALSE(overlaps(fp[i], fp[j]));
    }
}

TEST_CASE("城市：画出来的地面各块（路口、路段、人行道、地块）互不重叠并铺满地图") {
    // 渲染层画的正是这些块；互不重叠才不会深度冲突（city.cpp 开头的说明）
    const CityLayout L = generateCity(CityParams{}, 5);
    std::vector<Rect2> tiles;
    double area = 0;
    for (const auto& a : L.areas) {
        using K = CityArea::Kind;
        if (a.kind == K::BlockGround) continue;  // 街区地面 = 地块拼起来，不画，不参与铺砖
        tiles.push_back(boundsOf(a.poly));
        area += tiles.back().size().x * tiles.back().size().y;
    }
    for (size_t i = 0; i < tiles.size(); ++i)
        for (size_t j = i + 1; j < tiles.size(); ++j) CHECK_FALSE(overlaps(tiles[i], tiles[j]));
    const glm::dvec2 s = L.mapMax - L.mapMin;
    CHECK(area == doctest::Approx(s.x * s.y));  // 不重叠 + 面积相等 = 正好铺满，没有缝
}

TEST_CASE("城市：出生点在原点，位于中间竖向大路的右侧车道") {
    const CityLayout L = generateCity(CityParams{}, 1);
    CHECK(L.spawn.x == doctest::Approx(0.0));
    CHECK(L.spawn.y == doctest::Approx(0.0));
    const double cx = L.lineX[kLines / 2], w = lineWidth(L.params, kLines / 2);
    CHECK(cx < 0.0);           // 车头朝 -Z 时右手是 +X，所以中线在出生点左边
    CHECK(-cx == doctest::Approx(w * 0.25));
    CHECK(L.lineZ[kLines / 2] < 0.0);      // 前方（-Z）是路口
    CHECK(L.lineZ[kLines / 2 + 1] > 0.0);  // 身后也是路口
}

TEST_CASE("回放文件头：seed 可写可读，旧文件没有 seed 时用默认种子") {
    std::ostringstream out;
    core::writeReplayHeader(out, core::ReplayHeader{1, "city", "h", 424242});
    core::writeReplayEnd(out, 10);
    std::istringstream in(out.str());
    core::ReplayReader r;
    std::string err;
    REQUIRE_MESSAGE(r.load(in, err), err);
    CHECK(r.header().seed == 424242u);

    std::istringstream old("{\"format\":\"delivery-replay\",\"version\":1,\"scene\":\"ride_flat\",\"tuningHash\":\"\"}\n0 W\n10 END\n");
    REQUIRE_MESSAGE(r.load(old, err), err);
    CHECK(r.header().seed == core::kDefaultSeed);

    std::istringstream bad("{\"format\":\"delivery-replay\",\"version\":1,\"seed\":-3}\n0 END\n");
    CHECK_FALSE(r.load(bad, err));
}

TEST_CASE("城市：街区转角留出拐弯空间（D045）") {
    // 每个街区的四个角，以路缘为起点、边长 = 人行道 + 最小缩进 + 转角留空 的方块里不能有楼。
    // 默认 3 + 1 + 4 = 8 m，加上小路的半个路宽 4 m，从路中线到转角楼房至少 12 m
    // （实测 19 km/h 入弯拐满 90° 要前进约 11 m，F010）
    for (std::uint64_t seed : {1ull, 7ull, 2026ull}) {
        CAPTURE(seed);
        const CityParams p;
        const CityLayout L = generateCity(p, seed);
        const double c = p.sidewalkM + p.setbackMin + p.cornerClear;
        for (const auto& a : L.areas) {
            if (a.kind != CityArea::Kind::BlockGround) continue;
            const Rect2 inner = boundsOf(a.poly);
            const glm::dvec2 bmin = inner.min - p.sidewalkM, bmax = inner.max + p.sidewalkM;  // 街区（含人行道）
            const Rect2 corners[4] = {{bmin, bmin + c},
                                      {{bmax.x - c, bmin.y}, {bmax.x, bmin.y + c}},
                                      {{bmin.x, bmax.y - c}, {bmin.x + c, bmax.y}},
                                      {bmax - c, bmax}};
            for (const auto& v : L.volumes)
                for (const auto& k : corners) CHECK_FALSE(overlaps(boundsOf(v.footprint), k));
        }
    }
}
