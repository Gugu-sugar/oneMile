#include <doctest/doctest.h>

#include <cmath>
#include <random>

#include "box/containers.h"

using box::BucketParams;
using box::Frustum;
using box::FryBucket;

namespace {

// 点到三角形的距离（Ericson §5.1.5 的简化版：投影在三角形里取平面距离，否则取到三条边的最近）
double pointTriangle(const glm::dvec3& p, const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c) {
    const auto seg = [&](const glm::dvec3& s0, const glm::dvec3& s1) {
        const glm::dvec3 d = s1 - s0;
        const double t = std::clamp(glm::dot(p - s0, d) / glm::dot(d, d), 0.0, 1.0);
        return glm::length(p - (s0 + d * t));
    };
    const glm::dvec3 n = glm::cross(b - a, c - a);
    const double nl = glm::length(n);
    if (nl > 1e-15) {
        const glm::dvec3 nn = n / nl;
        const glm::dvec3 q = p - glm::dot(p - a, nn) * nn;
        const double w0 = glm::dot(glm::cross(b - a, q - a), nn), w1 = glm::dot(glm::cross(c - b, q - b), nn),
                     w2 = glm::dot(glm::cross(a - c, q - c), nn);
        if (w0 >= 0 && w1 >= 0 && w2 >= 0) return std::abs(glm::dot(p - a, nn));
    }
    return std::min({seg(a, b), seg(b, c), seg(c, a)});
}

}  // namespace

TEST_CASE("薯条桶：截面是星形、上宽下窄、正面低背面高（A1 的几何）") {
    const BucketParams p;
    const FryBucket b(p);
    CHECK(b.starShaped());
    // 曲面在 ±x、±z 轴上的半宽正好是给定值（控制多边形按 6/(4 + 2k) 缩放过）
    constexpr double kPi = 3.14159265358979323846;
    CHECK(b.radius(0.0, 0.0) == doctest::Approx(0.5 * p.bottomW).epsilon(1e-3));
    CHECK(b.radius(kPi / 2, 0.0) == doctest::Approx(0.5 * p.bottomD).epsilon(1e-3));
    CHECK(b.radius(0.0, p.backH) == doctest::Approx(0.5 * p.topW).epsilon(1e-3));
    CHECK(b.radius(-kPi / 2, p.backH) == doctest::Approx(0.5 * p.topD).epsilon(1e-3));
    // 背面（+z，θ = π/2）最高、正面（−z）最低
    CHECK(b.rimHeight(kPi / 2) == doctest::Approx(p.backH).epsilon(1e-3));
    CHECK(b.rimHeight(-kPi / 2) == doctest::Approx(p.frontH).epsilon(1e-3));
    CHECK(b.rimHeight(0.0) > p.frontH);
    CHECK(b.rimHeight(0.0) < p.backH);
    // y 只和 v 有关、单调
    for (double v = 0.0; v < 1.0; v += 0.05) CHECK(b.heightAtV(v + 0.05) > b.heightAtV(v));
    CHECK(b.heightAtV(b.vAtHeight(0.042)) == doctest::Approx(0.042).epsilon(1e-9));
    // 外法线朝外
    for (double u = 0.0; u < 1.0; u += 0.1) {
        const glm::dvec3 q = b.surface(u, 0.5).p;
        CHECK(glm::dot(b.outwardNormal(u, 0.5), glm::dvec3(q.x, 0.0, q.z)) > 0.0);
    }
}

TEST_CASE("薯条桶：半径表的一阶距离和网格上的真实距离一致（误差 < 0.5 mm）") {
    const FryBucket b;
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    b.meshData(v, idx, 128, 32);
    // 只取外壁那一块网格（meshData 里第一块：(segU + 1) × (segV + 1) 个顶点）
    const size_t outerTris = static_cast<size_t>(128 * 32 * 2);
    std::mt19937 g(1);
    std::uniform_real_distribution<double> ang(-3.14159, 3.14159), off(-0.008, 0.008), hy(0.01, 0.07);
    const BucketParams& p = b.params();
    double worst = 0.0;
    for (int k = 0; k < 60; ++k) {
        const double th = ang(g), y = hy(g);
        const double r = b.radius(th, y) + off(g);
        const glm::dvec3 pt = b.toBox({r * std::cos(th), y, r * std::sin(th)});
        glm::dvec3 n;
        const double d = b.outerDistance(pt, n);
        double best = 1e9;
        for (size_t t = 0; t < outerTris; ++t) {
            const glm::dvec3 A(v[idx[3 * t]].pos), B(v[idx[3 * t + 1]].pos), C(v[idx[3 * t + 2]].pos);
            best = std::min(best, pointTriangle(pt, A, B, C));
        }
        worst = std::max(worst, std::abs(std::abs(d) - best));
    }
    (void)p;
    CHECK(worst < 0.0005);
}

TEST_CASE("薯条桶：壳、底、桶沿的有符号距离（桶里、壁里、桶外、桶沿上方）") {
    BucketParams p;
    p.yawDeg = 30.0;  // 转一下，顺便测坐标变换
    const FryBucket b(p);
    glm::dvec3 q, n;
    // 桶心、离底 3 cm：离桶壁、桶底都远（正距离），在轮廓里、在内腔里
    const glm::dvec3 c = b.toBox({0.0, 0.03, 0.0});
    CHECK(b.wallDistance(c, q, n) > 0.015);
    CHECK(b.bottomDistance(c, q, n) == doctest::Approx(0.03 - p.wall).epsilon(1e-6));
    CHECK(n.y == doctest::Approx(1.0));
    CHECK(b.inOutline(c));
    CHECK(b.inCavity(c));
    // 正面外壁外侧 1 cm：距离约 1 cm，法线指向外（本体 −z 转到箱子坐标）
    const double rf = b.radius(-3.14159265 / 2, 0.04);
    const glm::dvec3 out = b.toBox({0.0, 0.04, -(rf + 0.01)});
    const double d = b.wallDistance(out, q, n);
    CHECK(d == doctest::Approx(0.01).epsilon(0.03));
    const glm::dvec3 front = b.dirToBox({0.0, 0.0, -1.0});
    CHECK(glm::dot(n, front) > 0.98);
    CHECK_FALSE(b.inOutline(out));
    // 壁里（外壁往里 1 mm）：负距离
    CHECK(b.wallDistance(b.toBox({0.0, 0.04, -(rf - 0.001)}), q, n) < 0.0);
    // 正面桶沿正上方 1 cm：距离约 1 cm，法线朝上
    const double hf = b.rimHeight(-3.14159265 / 2);
    const glm::dvec3 above = b.toBox({0.0, hf + 0.01, -(b.radius(-3.14159265 / 2, hf) - 0.0015)});
    CHECK(b.wallDistance(above, q, n) == doctest::Approx(0.01).epsilon(0.05));
    CHECK(n.y > 0.95);
    // 最近点 q 在表面上：再查一次距离约为 0
    CHECK(std::abs(b.wallDistance(q, q, n)) < 2e-4);
}

TEST_CASE("锥台：里外、距离、法线") {
    const Frustum f{0.1, -0.1, -0.19, -0.07, 0.03, 0.045};
    glm::dvec3 q, n;
    // 侧面外 1 cm（半高处半径 0.0375）
    const double y = -0.13;
    CHECK(f.distance({0.1 + 0.0375 + 0.01, y, -0.1}, q, n) == doctest::Approx(0.01 * std::cos(std::atan(0.015 / 0.12))).epsilon(1e-6));
    CHECK(n.x > 0.99);
    // 顶上 2 cm
    CHECK(f.distance({0.1, -0.05, -0.1}, q, n) == doctest::Approx(0.02));
    CHECK(n.y == doctest::Approx(1.0));
    // 里面：离顶 1 cm 最近
    CHECK(f.distance({0.1, -0.08, -0.1}, q, n) == doctest::Approx(-0.01));
    CHECK(f.contains({0.1, -0.08, -0.1}));
    CHECK_FALSE(f.contains({0.1, -0.06, -0.1}));
}

TEST_CASE("容器摆放：四个角互不重叠、不碰碗、不出箱子") {
    const box::ContainerParams cp;
    const auto s = cp.solids();
    const FryBucket b(cp.bucket);
    const double bowlR = 0.086, half = 0.2;
    for (const Frustum& f : s) {
        const double R = std::max(f.r0, f.r1);
        CHECK(std::hypot(f.cx, f.cz) - R > bowlR + 0.005);
        CHECK(std::abs(f.cx) + R < half);
        CHECK(std::abs(f.cz) + R < half);
    }
    // 桶：最外一圈也不出箱子、不碰碗
    for (int k = 0; k < 64; ++k) {
        const double th = -3.14159 + k * 2 * 3.14159 / 64;
        const double r = b.radius(th, b.height());
        const glm::dvec3 q = b.toBox({r * std::cos(th), 0.0, r * std::sin(th)});
        CHECK(std::abs(q.x) < half);
        CHECK(std::abs(q.z) < half);
        CHECK(std::hypot(q.x, q.z) > bowlR + 0.005);
    }
}

TEST_CASE("旋转体网格：剖面拐角处法线不退化、方向朝外") {
    const box::CupParams cp;
    const box::MeshData m = box::cupBodyMesh(cp, -0.19);
    for (const gfx::Vertex& v : m.v) {
        CHECK(glm::length(v.normal) == doctest::Approx(1.0).epsilon(1e-4));
        // 杯身侧面（离底 > 1 cm、离口 > 1 cm）的法线朝外
        if (v.pos.y > -0.18f && v.pos.y < -0.19f + cp.h - 0.01) {
            const glm::dvec2 r(v.pos.x - cp.cx, v.pos.z - cp.cz);
            CHECK(glm::dot(glm::dvec2(v.normal.x, v.normal.z), r) > 0.0);
        }
    }
}

// ---------------- 薯条和容器（A3、A4）----------------
#include <chrono>
#include <memory>

#include "box/fries.h"

namespace {
// 和 BoxScene 的 box.layout = 1 一样的布局
box::FriesLayout bucketLayout() {
    box::FriesLayout l;
    const box::ContainerParams cp;
    l.bucket = std::make_shared<const FryBucket>(cp.bucket);
    l.extraSolids = cp.solids();
    return l;
}
}  // namespace

TEST_CASE("薯条桶：开局两层竖插成一簇、上面再斜插一把，都在桶里，落定后静止、不穿模（A3）") {
    box::Fries f;
    box::FriesParams p;
    const int planned = p.bucketStand + p.bucketUpper + p.looseCount;
    const auto t0 = std::chrono::steady_clock::now();
    f.reset(bucketLayout(), p);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    MESSAGE("落定 2 s 用了 ", ms, " ms；最大穿透 ", f.maxPenetration() * 1000.0, " mm；醒着 ", f.awakeCount());
    // 第 2 层靠低口的和最上面斜插的，落定时有一部分滚到桶外，会被拿走（见 Fries::reset）；剩下的都要在桶里
    const int total = static_cast<int>(f.bodies().size());
    MESSAGE("计划 ", planned, " 根，留下 ", total, " 根");
    CHECK(total >= p.bucketStand + p.bucketUpper / 2);
    CHECK(f.inTrayCount() == total);
    // 竖着：长轴和竖直方向的夹角，大多数在 30° 以内
    int upright = 0;
    for (const box::FriesBody& b : f.bodies()) {
        const glm::dvec3 u = b.rot * glm::dvec3(0.0, 1.0, 0.0);
        if (std::abs(u.y) > std::cos(glm::radians(30.0))) ++upright;
    }
    MESSAGE("竖着的（偏离竖直 < 30°）：", upright, " / ", total);
    CHECK(upright >= p.bucketStand / 2);
    // 再静置 1 s：没人被挤出去、穿透在允许范围内
    const box::BoxInput still;
    double worst = 0.0;
    for (int i = 0; i < 120; ++i) {
        f.step(still, p, 1.0 / 120.0);
        worst = std::max(worst, f.maxPenetration());
    }
    MESSAGE("静置 1 s 的最大穿透 ", worst * 1000.0, " mm，动能 ", f.kineticEnergy() * 1000.0, " mJ");
    CHECK(f.inTrayCount() == total);
    CHECK(worst < 0.0015);
    CHECK(f.kineticEnergy() < 1e-5);
}

TEST_CASE("容器挡薯条：从塑料盒、盘子、可乐杯正上方掉下来的薯条停在顶上（A4）") {
    const box::ContainerParams cp;
    const auto solids = cp.solids();
    for (const Frustum& s : solids) {
        box::Fries f;
        box::FriesParams p;
        p.count = 1;
        p.bucketStand = 1;
        p.looseCount = 0;
        p.settleTime = 0.0;
        f.reset(bucketLayout(), p);
        box::FriesBody& b = f.bodiesForTest()[0];
        b = box::FriesBody{};
        b.pos = {s.cx, s.y1 + 0.03, s.cz};
        b.rot = glm::angleAxis(1.5707963, glm::dvec3(1.0, 0.0, 0.0));  // 平躺
        const box::BoxInput still;
        for (int i = 0; i < 240; ++i) f.step(still, p, 1.0 / 120.0);
        CHECK(f.bodies()[0].pos.y == doctest::Approx(s.y1 + p.radius).epsilon(0.02));
    }
}

TEST_CASE("容器挡薯条：横着飞过去的薯条撞上杯壁弹回来，不穿过去（A4）") {
    const box::ContainerParams cp;
    const Frustum cup = cp.solids()[0];
    box::Fries f;
    box::FriesParams p;
    p.count = 1;
    p.bucketStand = 1;
    p.looseCount = 0;
    p.settleTime = 0.0;
    f.reset(bucketLayout(), p);
    box::FriesBody& b = f.bodiesForTest()[0];
    b = box::FriesBody{};
    b.pos = {cup.cx + 0.09, cup.y0 + 0.06, cup.cz};
    b.vel = {-2.0, 0.0, 0.0};  // 2 m/s 朝杯子飞
    const box::BoxInput still;
    double minX = 1.0;
    for (int i = 0; i < 120; ++i) {
        f.step(still, p, 1.0 / 120.0);
        minX = std::min(minX, f.bodies()[0].pos.x);
    }
    CHECK(minX > cup.cx + cup.radiusAt(cup.y0 + 0.06) - 0.001);
}

// ---------------- 液滴和容器（A4）----------------
#include "box/splash.h"

namespace {
constexpr double kSDt = 1.0 / 120.0;
const glm::dvec3 kG(0.0, -9.81, 0.0);
box::SplashWorld containerWorld(const FryBucket& b) {
    box::SplashWorld w;  // 默认箱子：半宽 0.2、箱底 −0.19、碗沿 −0.129、碗沿外缘 0.086
    w.hasTray = false;
    w.bucket = &b;
    w.solids = box::ContainerParams{}.solids();
    return w;
}
box::SplashParams plainDrops() {
    box::SplashParams p;
    p.blobMin = p.blobMax = 1e-7;
    p.jitter = p.upSpeed = p.posJitter = 0.0;
    p.stagger = false;
    p.crownMax = 0;
    return p;
}
// 从碗沿某个方向洒 0.1 mL，速度 speed，跑到落地或被接住
box::Splash throwDrop(const box::SplashWorld& w, glm::dvec2 dir, double speed, box::Stain& st) {
    box::Splash s;
    s.reset();
    dir = glm::normalize(dir);
    box::SoupSwe::SpillEvent e;
    e.pos = dir * w.lipRadius;
    e.dir = dir;
    e.volume = 1e-7;
    e.speed = speed;
    const box::SplashParams p = plainDrops();
    s.step({e}, kG, kSDt, p, w, st, box::StainParams{}, true);
    for (int i = 0; i < 240 && s.alive() > 0; ++i) s.step({}, kG, kSDt, p, w, st, box::StainParams{}, true);
    return s;
}
}  // namespace

TEST_CASE("容器挡液滴：落到盘子上被接住，撞到塑料盒侧面顺着滑到箱底（A4）") {
    const FryBucket b;
    const box::SplashWorld w = containerWorld(b);
    const box::ContainerParams cp;
    {   // 朝左前的盘子，1.1 m/s：飞约 10 cm 落在盘子上
        box::Stain st;
        st.reset(0.2, 0.086, 0.061);
        const box::Splash s = throwDrop(w, {cp.plate.cx, cp.plate.cz}, 1.1, st);
        CHECK(s.alive() == 0);
        CHECK(s.trayVolume() == doctest::Approx(1e-7));
        CHECK(st.volume() == 0.0);
    }
    {   // 朝右前的塑料盒，0.5 m/s：盒顶比碗沿高，撞在侧面上，滑下去落在盒子外面的箱底
        box::Stain st;
        st.reset(0.2, 0.086, 0.061);
        const box::Splash s = throwDrop(w, {cp.tub.cx, cp.tub.cz}, 0.5, st);
        CHECK(s.alive() == 0);
        CHECK(s.trayVolume() == 0.0);
        CHECK(s.landedVolume() == doctest::Approx(1e-7));
        CHECK(st.volume() > 0.0);
    }
}

TEST_CASE("容器挡液滴：从高处落进薯条桶算「落进纸盒」；低处撞到桶外壁滑到箱底（A4）") {
    const FryBucket b;
    const glm::dvec3 c = b.toBox(glm::dvec3(0.0));
    {   // 从高处（碗沿当作在 y = 0）抛进桶口
        box::SplashWorld w = containerWorld(b);
        w.rimTopY = 0.0;
        box::Stain st;
        st.reset(0.2, 0.086, 0.19);
        const box::Splash s = throwDrop(w, {c.x, c.z}, 0.76, st);
        CHECK(s.alive() == 0);
        CHECK(s.trayVolume() == doctest::Approx(1e-7));
    }
    {   // 碗沿高度、1 m/s：飞到桶跟前时离箱底约 2.6 cm，低于桶沿，撞在外壁上
        const box::SplashWorld w = containerWorld(b);
        box::Stain st;
        st.reset(0.2, 0.086, 0.061);
        const box::Splash s = throwDrop(w, {c.x, c.z}, 1.0, st);
        CHECK(s.alive() == 0);
        CHECK(s.trayVolume() == 0.0);
        CHECK(s.landedVolume() == doctest::Approx(1e-7));
    }
}

// ---------------- 方条薯条的网格（T024 修订）----------------
#include "box/box_scene.h"

TEST_CASE("方条薯条网格：圆角长方体，尺寸对、法线是单位向量且朝外、截面是方的") {
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    const float a = 0.0035f, c = 0.001f, hl = 0.039f;
    box::fryMeshData(a, c, hl, 4, v, idx);
    REQUIRE(!v.empty());
    REQUIRE(idx.size() % 3 == 0);
    glm::vec3 mn(1e9f), mx(-1e9f);
    float maxCorner = 0.0f;
    for (const gfx::Vertex& p : v) {
        CHECK(glm::length(p.normal) == doctest::Approx(1.0f).epsilon(1e-4));
        mn = glm::min(mn, p.pos);
        mx = glm::max(mx, p.pos);
        if (std::abs(p.pos.y) < hl - c) maxCorner = std::max(maxCorner, std::hypot(p.pos.x, p.pos.z));
    }
    CHECK(mx.x == doctest::Approx(a).epsilon(1e-4));
    CHECK(mn.z == doctest::Approx(-a).epsilon(1e-4));
    CHECK(mx.y == doctest::Approx(hl).epsilon(1e-4));
    // 截面的「对角半径」= (a − c)·√2 + c：比圆（= a）大，说明是方的
    CHECK(maxCorner == doctest::Approx((a - c) * std::sqrt(2.0f) + c).epsilon(1e-3));
    // 每个不退化的三角形，几何法线和顶点法线同向（朝外）
    int bad = 0, tris = 0;
    for (size_t k = 0; k < idx.size(); k += 3) {
        const gfx::Vertex &p0 = v[idx[k]], &p1 = v[idx[k + 1]], &p2 = v[idx[k + 2]];
        const glm::vec3 g = glm::cross(p1.pos - p0.pos, p2.pos - p0.pos);
        if (glm::length(g) < 1e-12f) continue;
        ++tris;
        if (glm::dot(g, p0.normal + p1.normal + p2.normal) <= 0.0f) ++bad;
    }
    CHECK(tris > 100);
    CHECK(bad == 0);
}
