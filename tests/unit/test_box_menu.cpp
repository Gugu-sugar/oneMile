// T026：箱子的清单（满箱 → 一单单拿走）和快照（R 重来本单）
#include <doctest/doctest.h>

#include "box/box_scene.h"
#include "box/containers.h"
#include "box/food.h"
#include "box/fries.h"

using namespace box;

namespace {
constexpr double kDt = 1.0 / 120.0;

BoxInput braking(double a) {
    BoxInput in;
    in.linAccel = glm::vec3(0.0f, 0.0f, static_cast<float>(a));  // 车头朝 -z，减速时加速度朝 +z（车尾）
    return in;
}

int inPlate(const Fries& f) {
    int n = 0;
    for (const FriesBody& b : f.bodies()) n += f.isInTray(b) ? 1 : 0;
    return n;
}
}  // namespace

TEST_CASE("T026 箱子清单：默认是旧清单（汤 + 薯条 + 三个空容器），和 T024 的布局一样") {
    BoxScene box;
    box.reset();
    CHECK(box.items() == kFoodLegacy);
    const FriesLayout ref = BoxScene::readFriesLayout();
    CHECK(box.fries().layout().hasBowl);
    CHECK(static_cast<bool>(box.fries().layout().bucket) == static_cast<bool>(ref.bucket));
    CHECK(box.fries().layout().extraSolids.size() == ref.extraSolids.size());
    CHECK(box.dumplings().bodies().empty());
    CHECK(box.itemFraction(kFoodCola) == doctest::Approx(1.0));  // 没有的那样算完好
}

TEST_CASE("T026 箱子清单：满箱开局，煎饺都在盘子上，静止时可乐、酸辣粉不漏") {
    BoxScene box;
    box.setMenu(kFoodAll);
    box.reset();
    REQUIRE(box.items() == kFoodAll);
    CHECK(box.dumplings().bodies().size() == 10);
    CHECK(inPlate(box.dumplings()) == 10);
    CHECK(box.fries().fraction() == doctest::Approx(1.0));
    for (int i = 0; i < 120; ++i) box.step(BoxInput{}, kDt);
    CHECK(box.itemFraction(kFoodDumpling) == doctest::Approx(1.0));
    CHECK(box.itemFraction(kFoodCola) == doctest::Approx(1.0));
    CHECK(box.itemFraction(kFoodTub) == doctest::Approx(1.0));
    CHECK(box.leakedVolume() == 0.0);
}

TEST_CASE("T026 箱子清单：送一单拿走一单的容器和里面的东西，碰撞体跟着换，比例停在拿走那一刻") {
    BoxScene box;
    box.setMenu(kFoodAll);
    box.reset();
    const size_t solids0 = box.fries().layout().extraSolids.size();
    REQUIRE(solids0 == 3);

    box.removeItems(kFoodFries | kFoodCola);  // 第 1 单
    CHECK(box.items() == (kFoodSoup | kFoodDumpling | kFoodTub));
    CHECK(box.fries().bodies().empty());  // 全在桶里，一起拿走了
    CHECK_FALSE(box.fries().layout().bucket);
    CHECK(box.fries().layout().extraSolids.size() == 2);
    CHECK(box.fries().layout().hasBowl);
    CHECK(box.itemFraction(kFoodFries) == doctest::Approx(1.0));
    for (int i = 0; i < 60; ++i) box.step(BoxInput{}, kDt);  // 拿走以后照样能推进

    box.removeItems(kFoodSoup | kFoodDumpling);  // 第 2 单
    CHECK(box.items() == kFoodTub);
    CHECK_FALSE(box.fries().layout().hasBowl);
    CHECK(box.fries().layout().extraSolids.size() == 1);
    CHECK(box.dumplings().bodies().empty());
    CHECK(box.warningGap() > 0.5);  // 汤送走了，不预警
    for (int i = 0; i < 60; ++i) box.step(braking(6.0), kDt);
    CHECK(box.itemFraction(kFoodSoup) == doctest::Approx(1.0));  // 停在送走那一刻（静止时没洒）

    box.removeItems(kFoodTub);  // 第 3 单
    CHECK(box.items() == 0);
    CHECK(box.fries().layout().extraSolids.empty());
    box.removeItems(kFoodTub);  // 已经没有的再拿一次：什么都不变
    CHECK(box.items() == 0);
}

TEST_CASE("T026 箱子快照：还原以后再走同一段输入，结果和第一次逐位相同（汤、薯条、煎饺、可乐、湿痕）") {
    BoxScene box;
    box.setMenu(kFoodAll);
    box.reset();
    for (int i = 0; i < 60; ++i) box.step(BoxInput{}, kDt);
    const auto snap = box.snapshot();
    const double soup0 = box.soupVolume();

    // 一段狠的：急刹 1 秒（汤洒、酸辣粉从盖缝渗），再静止 1 秒
    const auto run = [&] {
        for (int i = 0; i < 120; ++i) box.step(braking(9.0), kDt);
        for (int i = 0; i < 120; ++i) box.step(BoxInput{}, kDt);
    };
    run();
    const double soupA = box.soupVolume(), leakA = box.leakedVolume(), stainA = box.stain().volume();
    const glm::dvec3 fryA = box.fries().bodies().front().pos, dumpA = box.dumplings().bodies().front().pos;
    CHECK(leakA > 0.0);  // 酸辣粉从盖缝渗出来了
    CHECK(stainA > 0.0);
    CHECK(soupA < soup0);

    box.restore(*snap);
    CHECK(box.soupVolume() == doctest::Approx(soup0));
    CHECK(box.leakedVolume() == 0.0);
    run();
    CHECK(box.soupVolume() == soupA);
    CHECK(box.leakedVolume() == leakA);
    CHECK(box.stain().volume() == stainA);
    CHECK(box.fries().bodies().front().pos == fryA);
    CHECK(box.dumplings().bodies().front().pos == dumpA);
}

TEST_CASE("T026 快照：拿走过的东西还原以后还是拿走的；湿痕纹理代数往上加（渲染端会清空重画）") {
    BoxScene box;
    box.setMenu(kFoodAll);
    box.reset();
    box.removeItems(kFoodFries | kFoodCola);
    const auto snap = box.snapshot();
    const unsigned gen0 = box.stain().generation();
    box.removeItems(kFoodSoup | kFoodDumpling);
    box.restore(*snap);
    CHECK(box.items() == (kFoodSoup | kFoodDumpling | kFoodTub));
    CHECK(box.fries().layout().extraSolids.size() == 2);
    CHECK(box.fries().layout().hasBowl);
    CHECK(box.dumplings().bodies().size() == 10);
    CHECK(box.stain().generation() > gen0);
}

TEST_CASE("T026 盘子剖面的有符号距离：盘心上方、盘沿上方、盘子里面、轴上") {
    const PlateParams pp;
    const std::vector<glm::dvec2> sec = plateSection(pp);
    const glm::dvec2 c(pp.cx, pp.cz);
    const double floorY = -0.19, well = plateWellY(pp);
    glm::dvec3 q, n;
    // 盘心正上方 1 cm：离盘心上表面 1 cm，法线朝上（轴上那条边不算表面）
    double d = dishDistance(c, floorY, sec, {pp.cx, floorY + well + 0.01, pp.cz}, q, n);
    CHECK(d == doctest::Approx(0.01));
    CHECK(n.y == doctest::Approx(1.0));
    // 盘沿顶上方 5 mm（盘沿顶在 ρ = r − 4 mm、高 h）
    d = dishDistance(c, floorY, sec, {pp.cx + pp.r - 0.004, floorY + pp.h + 0.005, pp.cz}, q, n);
    CHECK(d == doctest::Approx(0.005).epsilon(1e-6));
    // 盘子实体里面（盘心下面 2 mm）：负的，法线朝上把东西推回盘面
    d = dishDistance(c, floorY, sec, {pp.cx + 0.01, floorY + well - 0.002, pp.cz}, q, n);
    CHECK(d == doctest::Approx(-0.002));
    CHECK(n.y == doctest::Approx(1.0));
    // 盘子外面、箱底上方：正的
    d = dishDistance(c, floorY, sec, {pp.cx + pp.r + 0.01, floorY + 0.005, pp.cz}, q, n);
    CHECK(d == doctest::Approx(0.01));
    CHECK(n.x == doctest::Approx(1.0));
}

TEST_CASE("T026 煎饺：落定后都稳稳堆在盘子里，不穿进盘子") {
    BoxScene box;
    box.setMenu(kFoodAll);
    box.reset();
    const Fries& d = box.dumplings();
    REQUIRE(d.bodies().size() == 10);
    const double well = d.layout().plate.topY;
    for (const FriesBody& b : d.bodies()) {
        CHECK(d.isInTray(b));
        CHECK(b.pos.y < well + 5.0 * d.radius());  // 两层叠放，没有飞出盘子
        CHECK(b.pos.y > well + 0.5 * d.radius());  // 没有穿进盘子
    }
}

TEST_CASE("T026 修订：月牙煎饺网格闭合、法线朝外、底面贴在 z=+radius") {
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    const float r = 0.007f, hl = 0.009f;
    box::dumplingMeshData(r, hl, 1.35f, 0.75f, v, idx);
    REQUIRE(!v.empty());
    REQUIRE(idx.size() % 3 == 0);
    float maxZ = -1e9f, minZ = 1e9f;
    for (const gfx::Vertex& p : v) {
        CHECK(glm::length(p.normal) == doctest::Approx(1.0f).epsilon(1e-3));
        maxZ = std::max(maxZ, p.pos.z);
        minZ = std::min(minZ, p.pos.z);
    }
    // 锅贴平底贴在 z = +r，顶部褶边在 -z 侧
    CHECK(maxZ == doctest::Approx(r).epsilon(1e-4));
    CHECK(minZ < 0.0f);
    // 绝大多数三角形面法线与顶点法线同向（朝外）
    int bad = 0, tris = 0;
    for (size_t k = 0; k < idx.size(); k += 3) {
        const gfx::Vertex &p0 = v[idx[k]], &p1 = v[idx[k + 1]], &p2 = v[idx[k + 2]];
        const glm::vec3 g = glm::cross(p1.pos - p0.pos, p2.pos - p0.pos);
        if (glm::length(g) < 1e-12f) continue;
        ++tris;
        if (glm::dot(g, p0.normal + p1.normal + p2.normal) <= 0.0f) ++bad;
    }
    CHECK(tris > 500);
    CHECK(bad == 0);
}

TEST_CASE("T026 修订：酸辣粉外卖碗上宽下窄、轻动不漏、急刹从盖缝（顶部高度）放出液滴") {
    const TubParams tp;
    CHECK(tp.r0 < tp.r * 0.75);  // 明显上宽下窄
    const MeshData body = tubBodyMesh(tp, -0.19);
    for (const gfx::Vertex& p : body.v) CHECK(glm::length(p.normal) == doctest::Approx(1.0f).epsilon(1e-3));

    BoxScene box;
    box.setMenu(kFoodTub);  // 只装酸辣粉
    box.reset();
    // 温和减速（2.5 m/s²）：1 秒不漏
    for (int i = 0; i < 120; ++i) box.step(braking(2.5), kDt);
    CHECK(box.leakedVolume() == 0.0);
    CHECK(box.splash().alive() == 0);
    // 急刹（9.0 m/s²）：刚漏出时液滴在盖缝附近高处（远高于箱底）
    bool sawRimDrop = false;
    const double floorY = BoxScene::readGeometry().floorY();
    for (int i = 0; i < 120; ++i) {
        box.step(braking(9.0), kDt);
        for (const SplashParticle& q : box.splash().particles())
            if (q.generation == 2 && q.pos.y > floorY + 0.03) sawRimDrop = true;
    }
    CHECK(box.leakedVolume() > 0.0);
    CHECK(sawRimDrop);
}
