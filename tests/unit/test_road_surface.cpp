#include <doctest/doctest.h>

#include <cmath>

#include "ride/city_gen.h"
#include "ride/road_surface.h"

using namespace ride;

namespace {
constexpr double kR = 0.25;  // 轮子半径
const glm::dvec2 kFwd(0.0, -1.0);  // 沿 -Z 行驶

// 横跨 x ∈ [-4, 4]、中心在 z = zc 的减速带
RoadSurface oneBump(double zc, double h = 0.05, double w = 0.35) {
    RoadSurface s;
    RoadBump b;
    b.a = {-4.0, zc};
    b.b = {4.0, zc};
    b.height = h;
    b.width = w;
    s.addBump(b);
    s.finalize();
    return s;
}
}  // namespace

TEST_CASE("路面：减速带剖面（顶点、边沿、两端以外为 0）（A7）") {
    const RoadSurface s = oneBump(-10.0);
    CHECK(s.height({0.0, -10.0}) == doctest::Approx(0.05));
    CHECK(s.height({0.0, -10.0 + 0.175}) == doctest::Approx(0.0).epsilon(1e-12));
    CHECK(s.height({0.0, -10.0 + 0.0875}) == doctest::Approx(0.025));  // 半宽的一半：余弦剖面正好一半高
    CHECK(s.height({0.0, -9.0}) == 0.0);
    CHECK(s.height({5.0, -10.0}) == 0.0);  // 超出减速带两端
    CHECK(s.featureAt({0.0, -10.0}, kR) == RoadFeature::Bump);
    CHECK(s.featureAt({0.0, -12.0}, kR) == RoadFeature::None);
}

TEST_CASE("路面：坑洼和井盖都是平底直边（修订 1）（A7）") {
    RoadSurface s;
    s.addDip({RoadDip::Kind::Pothole, {0.0, -5.0}, 0.4, 0.08});
    s.addDip({RoadDip::Kind::Manhole, {0.0, -15.0}, 0.35, 0.015});
    s.finalize();
    CHECK(s.height({0.0, -5.0}) == doctest::Approx(-0.08));
    CHECK(s.height({0.0, -5.39}) == doctest::Approx(-0.08));  // 平底一直到边
    CHECK(s.height({0.0, -5.41}) == 0.0);
    CHECK(s.height({0.0, -15.0}) == doctest::Approx(-0.015));
    CHECK(s.height({0.0, -15.34}) == doctest::Approx(-0.015));  // 平底一直到边
    CHECK(s.height({0.0, -15.36}) == 0.0);
    CHECK(s.featureAt({0.0, -5.0}, kR) == RoadFeature::Pothole);
    CHECK(s.featureAt({0.0, -15.0}, kR) == RoadFeature::Manhole);
}

TEST_CASE("轮子包络：平路等于路面，台阶轮廓是半径 r 的圆弧（A7）") {
    RoadSurface s;
    s.addStep({{{-4.0, -20.0}, {4.0, -10.0}}, 0.15});  // z ∈ [-20, -10] 是人行道
    s.finalize();
    CHECK(s.contactHeight({0.0, 0.0}, kFwd, kR) == 0.0);
    CHECK(s.contactHeight({0.0, -15.0}, kFwd, kR) == doctest::Approx(0.15));
    // 轮子最低点离台阶边沿 x（还没骑上去）：接触高度 = 0.15 − (r − √(r² − x²))
    for (double x : {0.05, 0.1, 0.2, 0.229}) {
        const double expect = std::max(0.0, 0.15 - (kR - std::sqrt(kR * kR - x * x)));
        CHECK(s.contactHeight({0.0, -10.0 + x}, kFwd, kR) == doctest::Approx(expect).epsilon(1e-9));
    }
    // 离边沿超过 √(r² − (r − 0.15)²) ≈ 0.229 m 时还没碰到
    CHECK(s.contactHeight({0.0, -10.0 + 0.24}, kFwd, kR) == 0.0);
    CHECK(s.featureAt({0.0, -15.0}, kR) == RoadFeature::Step);
}

TEST_CASE("轮子包络：沿着路走，接触高度连续，没有跳变（A3、A7）") {
    RoadSurface s;
    RoadBump b;
    b.a = {-4.0, -10.0};
    b.b = {4.0, -10.0};
    s.addBump(b);
    s.addDip({RoadDip::Kind::Pothole, {0.0, -14.0}, 0.4, 0.06});
    s.addDip({RoadDip::Kind::Manhole, {0.0, -18.0}, 0.35, 0.015});
    s.addStep({{{-4.0, -30.0}, {4.0, -22.0}}, 0.15});
    s.finalize();
    double prev = s.contactHeight({0.0, -8.0}, kFwd, kR);
    double maxJump = 0;
    for (int i = 1; i <= 24000; ++i) {  // 每 1 mm 采一次，走 24 m
        const double w = s.contactHeight({0.0, -8.0 - i * 0.001}, kFwd, kR);
        maxJump = std::max(maxJump, std::abs(w - prev));
        prev = w;
    }
    // 台阶第一次接触时轮心斜率约 2.3，1 mm 内最多变 2.3 mm；其余地方远小于此。没有「一步跳好几厘米」
    CHECK(maxJump < 0.003);
}

TEST_CASE("轮子包络：比轮子窄的坑掉不到底，宽的坑能落到底（A7）") {
    RoadSurface s;
    s.addDip({RoadDip::Kind::Pothole, {0.0, -5.0}, 0.15, 0.08});   // 直径 30 cm，比轮子（直径 50 cm）窄
    s.addDip({RoadDip::Kind::Pothole, {0.0, -10.0}, 0.40, 0.08});  // 直径 80 cm
    s.addDip({RoadDip::Kind::Manhole, {0.0, -15.0}, 0.35, 0.015});
    s.finalize();
    // 窄坑：轮子架在两条边上，只能下沉 r − √(r² − R²) = 0.25 − 0.2 = 5 cm
    CHECK(s.contactHeight({0.0, -5.0}, kFwd, kR) == doctest::Approx(-0.05).epsilon(1e-9));
    CHECK(s.contactHeight({0.0, -10.0}, kFwd, kR) == doctest::Approx(-0.08));
    CHECK(s.contactHeight({0.0, -15.0}, kFwd, kR) == doctest::Approx(-0.015));
}

TEST_CASE("马路牙子斜坡：坡上高度线性、接触高度连续、坡度受限（修订 1）（A3、A7）") {
    RoadSurface s;
    s.addStep({{{-4.0, -20.0}, {4.0, -10.0}}, 0.15});  // z ∈ [-20, -10] 是人行道
    s.setCurbBevel(0.6);
    s.finalize();
    CHECK(s.height({0.0, -10.0 + 0.3}) == doctest::Approx(0.075));  // 坡的正中间：一半高
    CHECK(s.height({0.0, -10.0 + 0.61}) == 0.0);
    CHECK(s.height({0.0, -15.0}) == doctest::Approx(0.15));
    CHECK(s.featureAt({0.0, -10.0 + 0.3}, kR) == RoadFeature::Step);
    // 从路面骑上人行道再骑下来：每 1 mm 的变化不超过坡度 0.25（0.15 / 0.6）对应的 0.25 mm 太多
    double prev = s.contactHeight({0.0, -8.0}, kFwd, kR), maxJump = 0;
    for (int i = 1; i <= 16000; ++i) {
        const double w = s.contactHeight({0.0, -8.0 - i * 0.001}, kFwd, kR);
        maxJump = std::max(maxJump, std::abs(w - prev));
        prev = w;
    }
    CHECK(maxJump < 0.00026);
    // 没有斜坡时同一处的第一次接触斜率约 2.3
    RoadSurface sharp;
    sharp.addStep({{{-4.0, -20.0}, {4.0, -10.0}}, 0.15});
    sharp.finalize();
    CHECK(sharp.contactHeight({0.0, -10.0 + 0.228}, kFwd, kR) - sharp.contactHeight({0.0, -10.0 + 0.229}, kFwd, kR) >
          0.002);
}

TEST_CASE("城市路面：同种子相同、布局不变、都在路段内、离路口和彼此够远（A6、A7）") {
    const CityLayout L = generateCity(CityParams{}, 1);
    const std::uint64_t hashBefore = L.hash();
    const RoadParams P;
    const RoadSurface a = buildCityRoad(L, P, 1), b = buildCityRoad(L, P, 1);
    CHECK(L.hash() == hashBefore);
    CHECK(generateCity(CityParams{}, 1).hash() == hashBefore);  // 摆路面事件不影响城市本身
    REQUIRE(a.bumps().size() == b.bumps().size());
    REQUIRE(a.dips().size() == b.dips().size());
    for (size_t i = 0; i < a.dips().size(); ++i) CHECK(a.dips()[i].center == b.dips()[i].center);
    CHECK(a.bumps().size() > 10);  // 84 段路 × 0.35 ≈ 29
    CHECK(a.dips().size() > 20);
    MESSAGE("种子 1：减速带 " << a.bumps().size() << " 条，坑洼和井盖 " << a.dips().size() << " 个");

    // 每个坑都完整落在某个路段里，离路段两端（路口）≥ gap
    std::vector<Rect2> segs;
    for (const auto& ar : L.areas)
        if (ar.kind == CityArea::Kind::RoadSegment) segs.push_back(boundsOf(ar.poly));
    for (const auto& d : a.dips()) {
        bool inside = false;
        for (const Rect2& r : segs) {
            if (d.center.x - d.radius < r.min.x - 1e-9 || d.center.x + d.radius > r.max.x + 1e-9 ||
                d.center.y - d.radius < r.min.y - 1e-9 || d.center.y + d.radius > r.max.y + 1e-9)
                continue;
            const bool vertical = r.size().y > r.size().x;
            const double along = vertical ? d.center.y : d.center.x;
            const double lo = vertical ? r.min.y : r.min.x, hi = vertical ? r.max.y : r.max.x;
            inside = along - d.radius >= lo + P.gap - 1e-9 && along + d.radius <= hi - P.gap + 1e-9;
            break;
        }
        CHECK(inside);
    }
    // 坑和坑之间不重叠（留了 gap）
    for (size_t i = 0; i < a.dips().size(); ++i)
        for (size_t j = i + 1; j < a.dips().size(); ++j) {
            const auto &p = a.dips()[i], &q = a.dips()[j];
            CHECK(glm::length(p.center - q.center) >= p.radius + q.radius + P.gap - 1e-9);
        }
    // 不同种子：路面事件不同
    const RoadSurface c = buildCityRoad(L, P, 2);
    CHECK((c.dips().size() != a.dips().size() || c.dips()[0].center != a.dips()[0].center));
}
