#include <doctest/doctest.h>

#include <algorithm>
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

// ---------------------------------------------------------------- T014 缺口

namespace {
// 一条减速带线（同一段路、同一个沿路位置）上所有截的横向区间
struct BumpLine {
    Rect2 seg;
    bool vertical = false;
    double along = 0;
    std::vector<std::pair<double, double>> pieces;  // 横向 [l0, l1]
};
std::vector<BumpLine> bumpLines(const CityLayout& L, const RoadSurface& s) {
    std::vector<BumpLine> lines;
    for (const auto& b : s.bumps()) {
        const glm::dvec2 mid = (b.a + b.b) * 0.5;
        for (const auto& ar : L.areas) {
            if (ar.kind != CityArea::Kind::RoadSegment) continue;
            const Rect2 r = boundsOf(ar.poly);
            if (mid.x < r.min.x || mid.x > r.max.x || mid.y < r.min.y || mid.y > r.max.y) continue;
            const bool vertical = r.size().y > r.size().x;
            const double along = vertical ? b.a.y : b.a.x;
            const double l0 = vertical ? std::min(b.a.x, b.b.x) : std::min(b.a.y, b.b.y);
            const double l1 = vertical ? std::max(b.a.x, b.b.x) : std::max(b.a.y, b.b.y);
            BumpLine* line = nullptr;
            for (auto& q : lines)
                if (q.seg.min == r.min && q.seg.max == r.max && std::abs(q.along - along) < 1e-9) line = &q;
            if (!line) {
                lines.push_back({r, vertical, along, {}});
                line = &lines.back();
            }
            line->pieces.emplace_back(l0, l1);
            break;
        }
    }
    return lines;
}
// [s0, s1] 里没被减速带盖住的最长一段（只算平的部分：靠路缘的一侧扣掉马路牙子斜坡）
double widestGap(const BumpLine& line, double s0, double s1, double in0, double in1) {
    std::vector<std::pair<double, double>> p;
    for (const auto& q : line.pieces)
        if (q.second > s0 && q.first < s1) p.emplace_back(std::max(q.first, s0), std::min(q.second, s1));
    std::sort(p.begin(), p.end());
    double best = 0, cur = s0 + in0;
    for (const auto& q : p) {
        best = std::max(best, q.first - cur);
        cur = std::max(cur, q.second);
    }
    return std::max(best, s1 - in1 - cur);
}
}  // namespace

TEST_CASE("减速带缺口：种子 1–10 每条都有 ≥ 1.2 m 的平缺口，大路两个方向各一个（T014 A1）") {
    const RoadParams P;
    int lines = 0, majors = 0;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const CityLayout L = generateCity(CityParams{}, seed);
        const RoadSurface s = buildCityRoad(L, P, seed);
        for (const BumpLine& line : bumpLines(L, s)) {
            ++lines;
            const double lo = line.vertical ? line.seg.min.x : line.seg.min.y;
            const double hi = line.vertical ? line.seg.max.x : line.seg.max.y;
            const bool major = hi - lo > 10.0;  // 大路 14 m、小路 8 m
            if (major) {
                ++majors;
                const double mid = 0.5 * (lo + hi);
                CHECK(widestGap(line, lo, mid, P.curbBevel, 0.0) >= P.bumpGapMin - 1e-9);
                CHECK(widestGap(line, mid, hi, 0.0, P.curbBevel) >= P.bumpGapMin - 1e-9);
            } else {
                CHECK(widestGap(line, lo, hi, P.curbBevel, P.curbBevel) >= P.bumpGapMin - 1e-9);
            }
            // 还是一条「减速带」：盖住的总宽度至少一半
            double covered = 0;
            for (const auto& q : line.pieces) covered += q.second - q.first;
            CHECK(covered >= 0.5 * (hi - lo));
        }
    }
    MESSAGE("种子 1–10：减速带 " << lines << " 条，其中大路 " << majors << " 条");
    CHECK(lines > 100);
    CHECK(majors > 10);
}

TEST_CASE("减速带缺口：沿缺口中线骑过去，路面是平的（T014 A2）") {
    const RoadParams P;
    const CityLayout L = generateCity(CityParams{}, 1);
    const RoadSurface s = buildCityRoad(L, P, 1);
    int checked = 0;
    for (const BumpLine& line : bumpLines(L, s)) {
        // 找缝：把各截排序，取相邻两截之间或者截和路缘之间最宽的那段的中点
        const double lo = line.vertical ? line.seg.min.x : line.seg.min.y;
        const double hi = line.vertical ? line.seg.max.x : line.seg.max.y;
        auto p = line.pieces;
        std::sort(p.begin(), p.end());
        double bestW = 0, bestC = 0, cur = lo + P.curbBevel;
        for (const auto& q : p) {
            if (q.first - cur > bestW) bestW = q.first - cur, bestC = 0.5 * (q.first + cur);
            cur = std::max(cur, q.second);
        }
        if (hi - P.curbBevel - cur > bestW) bestW = hi - P.curbBevel - cur, bestC = 0.5 * (hi - P.curbBevel + cur);
        REQUIRE(bestW >= P.bumpGapMin - 1e-9);
        for (double d = -1.0; d <= 1.0; d += 0.01) {
            const glm::dvec2 pt = line.vertical ? glm::dvec2(bestC, line.along + d) : glm::dvec2(line.along + d, bestC);
            CHECK(s.height(pt) == 0.0);
        }
        ++checked;
    }
    CHECK(checked > 10);
}

TEST_CASE("减速带端头斜坡：横着蹭过端头，高度连续、端点为 0（T014 A2）") {
    RoadSurface s;
    RoadBump b;
    b.a = {-2.0, 0.0};
    b.b = {2.0, 0.0};
    b.height = 0.055;
    b.width = 0.35;
    b.taper = 0.3;
    s.addBump(b);
    s.finalize();
    CHECK(s.height({-2.0, 0.0}) == doctest::Approx(0.0));
    CHECK(s.height({-1.7, 0.0}) == doctest::Approx(0.055));
    CHECK(s.height({-1.85, 0.0}) == doctest::Approx(0.0275));
    CHECK(s.height({0.0, 0.0}) == doctest::Approx(0.055));
    // 沿减速带方向 1 cm 一步：最陡处斜率 = H·π/(2·taper) = 0.055 × π / 0.6 ≈ 0.29，即每 1 cm 约 2.9 mm（直上直下时一步跳 55 mm）
    double prev = s.height({-2.5, 0.0}), maxStep = 0;
    for (double x = -2.49; x <= 2.5; x += 0.01) {
        const double h = s.height({x, 0.0});
        maxStep = std::max(maxStep, std::abs(h - prev));
        prev = h;
    }
    CHECK(maxStep < 0.0031);
    CHECK(maxStep > 0.0025);  // 也确认斜坡确实在：太平说明 taper 没生效
}

TEST_CASE("减速带缺口：坑洼、井盖和减速带沿路的位置都和缺口参数无关（独立随机数流，T014 A6）") {
    const CityLayout L = generateCity(CityParams{}, 3);
    RoadParams a, b;
    b.bumpGapMin = 2.5;
    b.bumpGapMax = 3.5;
    const RoadSurface sa = buildCityRoad(L, a, 3), sb = buildCityRoad(L, b, 3);
    REQUIRE(sa.dips().size() == sb.dips().size());
    for (size_t i = 0; i < sa.dips().size(); ++i) CHECK(sa.dips()[i].center == sb.dips()[i].center);
    const auto la = bumpLines(L, sa), lb = bumpLines(L, sb);
    REQUIRE(la.size() == lb.size());
    for (size_t i = 0; i < la.size(); ++i) CHECK(la[i].along == lb[i].along);
}
