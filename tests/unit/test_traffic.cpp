#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <map>

#include "ride/city_gen.h"
#include "ride/road_surface.h"
#include "ride/traffic.h"

using namespace ride;

namespace {

TrafficLights cityLights(std::uint64_t seed, TrafficParams p = {}) {
    const CityLayout city = generateCity(CityParams{}, seed);
    return TrafficLights::build(city, p, seed);
}

// 在 [t0, t0 + 一个周期) 里找一个 approach 是 want 颜色、而且离变色还有 ≥ 1 s 的时刻
double findTime(const TrafficLights& L, int a, LightColor want) {
    for (double t = 0.0; t < 200.0; t += 0.25) {
        const LightPhase ph = L.phase(a, t);
        if (ph.color == want && ph.remain >= 1.0) return t;
    }
    FAIL("找不到想要的灯色");
    return 0.0;
}

// 停止线局部坐标 → 世界：s 沿 n（> 0 在线内），lat 沿右手边
glm::dvec2 at(const Approach& a, double s, double lat) { return a.stop + a.n * s + a.right() * lat; }

bool rectsOverlap(const Rect2& a, const Rect2& b) {
    return a.min.x < b.max.x && b.min.x < a.max.x && a.min.y < b.max.y && b.min.y < a.max.y;
}
bool rectInside(const Rect2& inner, const Rect2& outer, double eps = 1e-9) {
    return inner.min.x >= outer.min.x - eps && inner.max.x <= outer.max.x + eps && inner.min.y >= outer.min.y - eps &&
           inner.max.y <= outer.max.y + eps;
}

}  // namespace

TEST_CASE("红绿灯：周期的边界时刻（手算，相位 0）（A1）") {
    const TrafficParams p;  // 绿 20、黄 3 → 周期 46，红 23
    CHECK(cycleLength(p) == doctest::Approx(46.0));
    // X 方向：[0, 20) 绿，[20, 23) 黄，[23, 46) 红
    CHECK(phaseAt(p, 0.0, LightAxis::X, 0.0).color == LightColor::Green);
    CHECK(phaseAt(p, 0.0, LightAxis::X, 0.0).remain == doctest::Approx(20.0));
    CHECK(phaseAt(p, 0.0, LightAxis::X, 19.99).color == LightColor::Green);
    CHECK(phaseAt(p, 0.0, LightAxis::X, 20.0).color == LightColor::Yellow);
    CHECK(phaseAt(p, 0.0, LightAxis::X, 20.0).remain == doctest::Approx(3.0));
    CHECK(phaseAt(p, 0.0, LightAxis::X, 23.0).color == LightColor::Red);
    CHECK(phaseAt(p, 0.0, LightAxis::X, 23.0).remain == doctest::Approx(23.0));
    CHECK(phaseAt(p, 0.0, LightAxis::X, 45.99).color == LightColor::Red);
    CHECK(phaseAt(p, 0.0, LightAxis::X, 46.0).color == LightColor::Green);
    // Z 方向晚 23 s：[0, 23) 红，[23, 43) 绿，[43, 46) 黄
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 0.0).color == LightColor::Red);
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 0.0).remain == doctest::Approx(23.0));
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 23.0).color == LightColor::Green);
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 23.0).remain == doctest::Approx(20.0));
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 43.0).color == LightColor::Yellow);
    CHECK(phaseAt(p, 0.0, LightAxis::Z, 46.0).color == LightColor::Red);
    // 相位偏移 0.5（= 23 s）：X 方向在 t = 0 时已经走到红灯开头
    CHECK(phaseAt(p, 0.5, LightAxis::X, 0.0).color == LightColor::Red);
    CHECK(phaseAt(p, 0.5, LightAxis::X, 0.0).remain == doctest::Approx(23.0));
    // 调了时长：绿 10、黄 2 → 周期 24
    TrafficParams q;
    q.green = 10.0;
    q.yellow = 2.0;
    CHECK(phaseAt(q, 0.0, LightAxis::X, 11.0).color == LightColor::Yellow);
    CHECK(phaseAt(q, 0.0, LightAxis::Z, 13.0).color == LightColor::Green);
}

TEST_CASE("红绿灯：两个方向互斥，各色时长对（逐步扫两个周期，各种相位）（A1）") {
    const TrafficParams p;
    const double dt = 1.0 / 120.0;
    for (double phase : {0.0, 0.123, 0.5, 0.987}) {
        std::map<int, int> stepsX;  // 每种颜色在 X 方向占几步
        for (long long n = 0; n < 2 * 46 * 120; ++n) {
            const double t = static_cast<double>(n) * dt;
            const LightPhase x = phaseAt(p, phase, LightAxis::X, t), z = phaseAt(p, phase, LightAxis::Z, t);
            // 至多一个方向能走（绿或黄）；没有全红间隔，所以正好一个
            const int go = (x.color != LightColor::Red ? 1 : 0) + (z.color != LightColor::Red ? 1 : 0);
            REQUIRE(go == 1);
            REQUIRE(x.remain > 0.0);
            REQUIRE(z.remain > 0.0);
            ++stepsX[static_cast<int>(x.color)];
        }
        // 两个周期：绿 40 s、黄 6 s、红 46 s（± 1 步的舍入）
        CHECK(std::abs(stepsX[0] - 40 * 120) <= 2);
        CHECK(std::abs(stepsX[1] - 6 * 120) <= 2);
        CHECK(std::abs(stepsX[2] - 46 * 120) <= 2);
    }
}

TEST_CASE("红绿灯：一小时后也不漂（A1）") {
    const TrafficParams p;
    // 3600 = 46 × 78 + 12 → 相位 0 时 X 方向绿灯、还剩 8 s
    const LightPhase a = phaseAt(p, 0.0, LightAxis::X, 3600.0);
    CHECK(a.color == LightColor::Green);
    CHECK(a.remain == doctest::Approx(8.0).epsilon(1e-9));
    // 和一个周期前的同一时刻完全同色、剩余时间一样（误差远小于一个物理步）
    for (double phase : {0.0, 0.3, 0.77}) {
        for (double t : {3600.0 + 1.0 / 120.0, 3611.5, 3622.99}) {
            const LightPhase x1 = phaseAt(p, phase, LightAxis::X, t), x0 = phaseAt(p, phase, LightAxis::X, t - 46.0 * 70);
            CHECK(x1.color == x0.color);
            CHECK(std::abs(x1.remain - x0.remain) < 1e-6);
        }
    }
}

TEST_CASE("红绿灯：同种子相位固定、换种子会变；改有灯概率不打乱相位（A1、A2）") {
    const TrafficLights a = cityLights(1), b = cityLights(1), c = cityLights(2);
    REQUIRE(a.lights().size() == b.lights().size());
    for (size_t i = 0; i < a.lights().size(); ++i) {
        CHECK(a.lights()[i].point == b.lights()[i].point);
        CHECK(a.lights()[i].phase == b.lights()[i].phase);
    }
    // 种子 2：大路 × 大路的 5 个路口一定都有灯，比较它们的相位
    int same = 0, compared = 0;
    for (const auto& la : a.lights())
        for (const auto& lc : c.lights())
            if (la.point == lc.point) {
                ++compared;
                if (la.phase == lc.phase) ++same;
            }
    CHECK(compared >= 5);
    CHECK(same == 0);
    // 概率改成 1：原来有灯的路口相位不变
    TrafficParams all;
    all.lightProb = 1.0;
    const TrafficLights d = cityLights(1, all);
    for (const auto& la : a.lights()) {
        bool found = false;
        for (const auto& ld : d.lights())
            if (ld.point == la.point) {
                found = true;
                CHECK(ld.phase == la.phase);
            }
        CHECK(found);
    }
}

TEST_CASE("红绿灯：哪些路口有灯（D058 选 A），种子 1–10（A2）") {
    int total = 0;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const CityLayout city = generateCity(CityParams{}, seed);
        const TrafficLights L = TrafficLights::build(city, TrafficParams{}, seed);
        int majorMajor = 0;
        for (const auto& l : L.lights()) {
            const bool mi = lineClass(l.gi) == RoadClass::Major, mj = lineClass(l.gj) == RoadClass::Major;
            CHECK((mi || mj));  // 小路 × 小路没有灯
            const bool corner = (l.gi == 0 || l.gi == kLines - 1) && (l.gj == 0 || l.gj == kLines - 1);
            CHECK_FALSE(corner);  // 四角的 L 形弯没有灯
            if (mi && mj) ++majorMajor;
            // 每个来车方向一组：来车方向数 = 连着的路段数
            CHECK(l.approaches.size() == city.points[static_cast<size_t>(l.point)].roads.size());
        }
        CHECK(majorMajor == 5);  // 大路 × 大路（不含四角）一定有
        CHECK(L.lights().size() >= 5);
        CHECK(L.lights().size() <= 29);
        total += static_cast<int>(L.lights().size());
        MESSAGE("种子 " << seed << "：" << L.lights().size() << " 个有灯路口，" << L.approaches().size() << " 根灯杆");
    }
    // 期望 5 + 24 × 0.4 = 14.6 个
    CHECK(total >= 120);
    CHECK(total <= 175);
    // 概率 0 → 只剩 5 个；概率 1 → 29 个；关掉 → 0 个
    TrafficParams p0, p1, off;
    p0.lightProb = 0.0;
    p1.lightProb = 1.0;
    off.enabled = false;
    CHECK(cityLights(3, p0).lights().size() == 5);
    CHECK(cityLights(3, p1).lights().size() == 29);
    CHECK(cityLights(3, off).empty());
    CHECK(cityLights(3, off).poleColliders().empty());
}

TEST_CASE("红绿灯：灯杆在人行道上，停止线不压路面事件，灯箱在来车车道上方（A2）") {
    TrafficParams all;
    all.lightProb = 1.0;  // 把能放灯的路口全放上，覆盖所有转角的情况
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const CityLayout city = generateCity(CityParams{}, seed);
        const TrafficLights L = TrafficLights::build(city, all, seed);
        const RoadSurface road = buildCityRoad(city, RoadParams{}, seed);
        const auto poles = L.poleColliders();
        REQUIRE(poles.size() == L.approaches().size());
        for (size_t i = 0; i < poles.size(); ++i) {
            const Rect2 pr{poles[i].min, poles[i].max};
            bool onSidewalk = false;
            for (const auto& a : city.areas) {
                const Rect2 ar = boundsOf(a.poly);
                if (a.kind == CityArea::Kind::Sidewalk && rectInside(pr, ar)) onSidewalk = true;
                if (a.kind == CityArea::Kind::Junction || a.kind == CityArea::Kind::RoadSegment) CHECK_FALSE(rectsOverlap(pr, ar));
            }
            CHECK(onSidewalk);
            for (const auto& v : city.volumes) CHECK_FALSE(rectsOverlap(pr, boundsOf(v.footprint)));
        }
        for (const auto& a : L.approaches()) {
            const glm::dvec2 r = a.right();
            // 灯箱：横向在来车那半边车道的中间
            CHECK(glm::dot(a.head - a.stop, r) == doctest::Approx(0.5 * a.halfW));
            // 停止线占的矩形（整条车行道宽）
            const glm::dvec2 c0 = a.stop - a.n * (0.5 * all.stopLineW) - r * a.halfW;
            const glm::dvec2 c1 = a.stop + a.n * (0.5 * all.stopLineW) + r * a.halfW;
            const Rect2 sr{glm::min(c0, c1), glm::max(c0, c1)};
            for (const auto& d : road.dips()) {
                const Rect2 dr{d.center - glm::dvec2(d.radius), d.center + glm::dvec2(d.radius)};
                CHECK_FALSE(rectsOverlap(sr, dr));
            }
            for (const auto& b : road.bumps()) {
                const glm::dvec2 h(0.5 * b.width);
                const Rect2 br{glm::min(b.a, b.b) - h, glm::max(b.a, b.b) + h};
                CHECK_FALSE(rectsOverlap(sr, br));
            }
        }
    }
}

TEST_CASE("红绿灯：闯红灯判定（A3）") {
    const TrafficLights L = cityLights(1);
    REQUIRE_FALSE(L.approaches().empty());
    const int ai = 0;
    const Approach& a = L.approaches()[ai];
    const double lane = 0.5 * a.halfW;  // 本方向车道中间
    const double tRed = findTime(L, ai, LightColor::Red);
    const double tGreen = findTime(L, ai, LightColor::Green);
    const double tYellow = findTime(L, ai, LightColor::Yellow);

    SUBCASE("红灯越线计一次，绿灯、黄灯越线不计") {
        RedRunDetector d;
        CHECK(d.step(L, at(a, -0.05, lane), at(a, 0.04, lane), tRed) == ai);
        CHECK(d.count() == 1);
        CHECK(d.lastEvent() == ai);
        RedRunDetector g;
        CHECK(g.step(L, at(a, -0.05, lane), at(a, 0.04, lane), tGreen) == -1);
        CHECK(g.step(L, at(a, -0.05, lane), at(a, 0.04, lane), tYellow) == -1);
        CHECK(g.count() == 0);
    }
    SUBCASE("停在线前不计；从路口里往外开不计") {
        RedRunDetector d;
        for (int k = 0; k < 100; ++k) d.step(L, at(a, -0.5, lane), at(a, -0.01, lane), tRed);
        CHECK(d.step(L, at(a, 0.3, lane), at(a, -0.3, lane), tRed) == -1);  // 往外
        CHECK(d.count() == 0);
        CHECK(d.lastEvent() == -1);
    }
    SUBCASE("推车退回线外再进来，算新的一次；在线内来回不重复计") {
        RedRunDetector d;
        d.step(L, at(a, -0.05, lane), at(a, 0.05, lane), tRed);
        d.step(L, at(a, 0.05, lane), at(a, 0.5, lane), tRed);   // 线内继续走
        d.step(L, at(a, 0.5, lane), at(a, 0.2, lane), tRed);    // 线内往回推，没出线
        CHECK(d.count() == 1);
        d.step(L, at(a, 0.2, lane), at(a, -0.1, lane), tRed);   // 推回线外
        d.step(L, at(a, -0.1, lane), at(a, 0.02, lane), tRed);  // 再进来
        CHECK(d.count() == 2);
    }
    SUBCASE("瞬移（重开）不判；从人行道绕过不计；逆行闯进去也算") {
        RedRunDetector d;
        CHECK(d.step(L, at(a, -20.0, lane), at(a, 5.0, lane), tRed) == -1);
        CHECK(d.step(L, at(a, -0.05, a.halfW + 1.0), at(a, 0.05, a.halfW + 1.0), tRed) == -1);
        CHECK(d.count() == 0);
        CHECK(d.step(L, at(a, -0.05, -lane), at(a, 0.05, -lane), tRed) == ai);  // 左半边 = 对向车道
        CHECK(d.count() == 1);
    }
}

TEST_CASE("红绿灯：前方最近的停止线（CSV 用）（A4）") {
    const TrafficLights L = cityLights(1);
    const int ai = 0;
    const Approach& a = L.approaches()[ai];
    const double lane = 0.5 * a.halfW;
    const auto h = L.ahead(at(a, -10.0, lane), a.n, 100.0);
    CHECK(h.approach == ai);
    CHECK(h.dist == doctest::Approx(10.0));
    // 车头背对路口：不是这一个
    CHECK(L.ahead(at(a, -10.0, lane), -a.n, 100.0).approach != ai);
    // 已经越线：不是这一个
    CHECK(L.ahead(at(a, 0.5, lane), a.n, 100.0).approach != ai);
    // 太远
    CHECK(L.ahead(at(a, -10.0, lane), a.n, 5.0).approach != ai);
}
