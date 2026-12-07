#include <doctest/doctest.h>

#include <cmath>
#include <cstring>

#include "box/splash.h"

using box::Splash;
using box::SplashParams;
using box::SplashWorld;
using box::Stain;
using box::StainParams;
using Event = box::SoupSwe::SpillEvent;

namespace {
constexpr double kDt = 1.0 / 120.0;
constexpr double kHalf = 0.2, kLip = 0.086, kFloor = -0.19, kRimTop = -0.129;
const glm::dvec3 kRest(0.0, -9.81, 0.0);

// 默认箱子：和 BoxScene 的默认尺寸一致（纸盒在碗右边）
SplashWorld world() {
    SplashWorld w;
    w.halfWidth = kHalf;
    w.floorY = kFloor;
    w.topY = 0.19;
    w.rimTopY = kRimTop;
    w.lipRadius = kLip;
    w.hasTray = true;
    w.trayMin = glm::dvec3(0.097, kFloor, -0.058);
    w.trayMax = glm::dvec3(0.173, -0.137, 0.058);
    return w;
}
// 关掉所有随机和二次飞溅：一滴汤就是一个确定的抛体
SplashParams plain() {
    SplashParams p;
    p.blobMin = p.blobMax = 1e-7;  // 每团都是 0.1 mL（测试里每次洒的量都是它的整数倍）
    p.jitter = 0.0;
    p.upSpeed = 0.0;
    p.posJitter = 0.0;
    p.stagger = false;
    p.crownMax = 0;
    return p;
}
Stain makeStain() {
    Stain s;
    s.reset(kHalf, kLip, kRimTop - kFloor);
    return s;
}
Event spill(glm::dvec2 pos, double volume, double speed) {
    Event e;
    e.pos = pos;
    e.dir = glm::dvec2(1.0, 0.0);
    e.volume = volume;
    e.speed = speed;
    return e;
}
// 跑到所有液滴都落地（最多 2 秒）
void drain(Splash& s, const glm::dvec3& g, const SplashParams& p, const SplashWorld& w, Stain& st) {
    const StainParams sp;
    for (int i = 0; i < 240 && s.alive() > 0; ++i) s.step({}, g, kDt, p, w, st, sp, true);
}
double ledgerError(const Splash& s) {
    return std::abs(s.emittedVolume() -
                    (s.pendingVolume() + s.airVolume() + s.landedVolume() + s.trayVolume() + s.fallbackVolume()));
}
}  // namespace

TEST_CASE("飞溅：落地时刻（求根公式）") {
    const double H = 0.061;
    CHECK(Splash::timeToFloor(H, 0.0, -9.81, 0.0, 1.0) == doctest::Approx(std::sqrt(2.0 * H / 9.81)));
    // 先往上抛：落地更晚，t = (v + √(v² + 2gH)) / g
    const double v = 0.5;
    CHECK(Splash::timeToFloor(H, v, -9.81, 0.0, 1.0) == doctest::Approx((v + std::sqrt(v * v + 2 * 9.81 * H)) / 9.81));
    CHECK(Splash::timeToFloor(H, 0.0, -9.81, 0.0, 0.01) < 0.0);  // 这一步里落不到
    CHECK(Splash::timeToFloor(H, 0.1, 0.0, 0.0, 10.0) < 0.0);    // 失重、往上飞：永远落不到
    CHECK(Splash::timeToFloor(H, -0.2, 0.0, 0.0, 10.0) == doctest::Approx(H / 0.2));  // 失重、往下飞：匀速
    // 刚从箱底溅起（离箱底 1 µm、往上 0.3 m/s）：要找的是飞起来再落下的那个根，不是 0
    CHECK(Splash::timeToFloor(1e-6, 0.3, -9.81, 0.0, 1.0) == doctest::Approx(2 * 0.3 / 9.81).epsilon(1e-3));
}

TEST_CASE("飞溅：g_eff 恒定、不加扰动时，液滴落点和 T008 的解析平抛相同（A3）") {
    const SplashWorld w = world();
    const glm::dvec3 gs[] = {kRest, {0.0, -9.81, -5.0} /*急刹*/, {4.0, -9.81, 0.0} /*左转*/};
    for (const glm::dvec3& g : gs) {
        Splash s;
        s.reset();
        Stain st = makeStain();
        const SplashParams p = plain();
        const glm::dvec2 rim(0.0, -0.08);
        s.step({spill(rim, 1e-7, 0.3)}, g, kDt, p, w, st, StainParams{}, true);
        CHECK(s.alive() == 1);
        drain(s, g, p, w, st);
        REQUIRE(s.alive() == 0);
        // 解析公式从同一个出发点（碗沿外缘）算
        const auto l = Stain::landing(glm::dvec2(0.0, -kLip), 0.3, g, kRimTop - kFloor, kHalf, kLip);
        CHECK(std::abs(st.centroid().x - l.pos.x) < 1e-4);
        CHECK(std::abs(st.centroid().y - l.pos.y) < 1e-4);
        CHECK(st.volume() == doctest::Approx(1e-7));
        CHECK(s.landedVolume() == doctest::Approx(1e-7));
    }
}

TEST_CASE("飞溅：落地太快时溅起小液滴，体积分出去但总量不变") {
    const SplashWorld w = world();
    SplashParams p = plain();
    p.crownMax = 10;
    p.crownDrop = 0.2e-7 / 3.0;  // 0.1 mL × 20% ÷ 它 = 3 颗
    p.crownFraction = 0.2;
    p.crownSpeed = 0.6;  // 从碗沿掉下 6.1 cm 落地时竖直速度约 1.09 m/s，会溅
    Splash s;
    s.reset();
    Stain st = makeStain();
    s.step({spill({0.0, -0.08}, 1e-7, 0.2)}, kRest, kDt, p, w, st, StainParams{}, true);
    drain(s, kRest, p, w, st);
    CHECK(s.spawned() == 4);  // 1 团 + 溅起 3 颗
    CHECK(s.blobsSpawned() == 1);
    CHECK(s.alive() == 0);
    CHECK(s.landedVolume() == doctest::Approx(1e-7));
    CHECK(st.volume() == doctest::Approx(1e-7));
    CHECK(ledgerError(s) < 1e-18);
}

TEST_CASE("飞溅：体积账本在任何时刻都对得上（A2），湿痕体积 = 落地 + 退回解析落点") {
    const SplashWorld w = world();
    SplashParams p;  // 默认参数：带随机扰动、二次飞溅
    p.maxParticles = 150;
    Splash s;
    s.reset();
    Stain st = makeStain();
    uint32_t r = 12345;
    auto rnd = [&]() {  // 测试自己的简单随机数（LCG）
        r = r * 1664525u + 1013904223u;
        return (r >> 8) * (1.0 / 16777216.0);
    };
    for (int i = 0; i < 1000; ++i) {
        // g_eff 来回变：刹车、转弯、颠簸
        const glm::dvec3 g(4.0 * std::sin(i * 0.05), -9.81 + 3.0 * std::sin(i * 0.3), -5.0 * std::cos(i * 0.02));
        std::vector<Event> ev;
        if (i % 7 < 3) {
            const int n = 1 + static_cast<int>(rnd() * 6);
            for (int k = 0; k < n; ++k) {
                const double th = rnd() * 6.2831853;
                ev.push_back(spill({0.08 * std::cos(th), 0.08 * std::sin(th)}, rnd() * 2e-6, 0.05 + 0.4 * rnd()));
            }
        }
        s.step(ev, g, kDt, p, w, st, StainParams{}, true);
        REQUIRE(ledgerError(s) < 1e-15);
        REQUIRE(s.alive() <= p.maxParticles);
        // 碰撞：不出箱壁，低于碗沿时不进碗脚
        for (const auto& q : s.particles()) {
            REQUIRE(std::abs(q.pos.x) <= kHalf + 1e-12);
            REQUIRE(std::abs(q.pos.z) <= kHalf + 1e-12);
            REQUIRE(q.pos.y >= kFloor);
            if (q.pos.y < kRimTop) REQUIRE(std::hypot(q.pos.x, q.pos.z) >= kLip - 1e-12);
        }
    }
    CHECK(s.fallbackVolume() > 0.0);  // 上限 150 滴一定会被挤满过
    CHECK(s.trayVolume() > 0.0);      // 往右边洒的会落进纸盒
    CHECK(st.volume() == doctest::Approx(s.landedVolume() + s.fallbackVolume()).epsilon(1e-12));
}

TEST_CASE("飞溅：确定性（同样的输入两次结果逐位相同，reset 后从头相同）") {
    const SplashWorld w = world();
    const SplashParams p;
    auto run = [&](Splash& s, Stain& st) {
        for (int i = 0; i < 24; ++i) {  // 前 20 步在洒，第 24 步时还有液滴在空中
            const glm::dvec3 g(0.0, -9.81, -6.0 + 0.1 * i);
            std::vector<Event> ev;
            if (i < 20) ev.push_back(spill({0.0, -0.08}, 3e-6, 0.3));
            s.step(ev, g, kDt, p, w, st, StainParams{}, true);
        }
    };
    Splash a, b;
    a.reset();
    b.reset();
    Stain sa = makeStain(), sb = makeStain();
    run(a, sa);
    run(b, sb);
    REQUIRE(a.alive() == b.alive());
    REQUIRE(a.alive() > 0);
    for (int k = 0; k < a.alive(); ++k) {
        const auto &qa = a.particles()[k], &qb = b.particles()[k];  // 结构体里有填充字节，逐个字段比
        CHECK(qa.pos == qb.pos);
        CHECK(qa.vel == qb.vel);
        CHECK(qa.volume == qb.volume);
        CHECK(qa.age == qb.age);
        CHECK(qa.seed == qb.seed);
        CHECK(qa.generation == qb.generation);
    }
    CHECK(sa.centroid().x == sb.centroid().x);
    CHECK(sa.centroid().y == sb.centroid().y);

    const glm::dvec3 first = a.particles()[0].pos;
    a.reset();
    Stain sc = makeStain();
    run(a, sc);
    CHECK(a.particles()[0].pos.x == first.x);
    CHECK(a.particles()[0].pos.z == first.z);
}

TEST_CASE("飞溅：落进纸盒的不进湿痕；一个事件按体积拆滴，有上限") {
    const SplashWorld w = world();
    SplashParams p = plain();
    p.maxPerEvent = 12;
    Splash s;
    s.reset();
    Stain st = makeStain();
    // 往右（+x）洒，0.3 m/s：落点 x ≈ 0.086 + 0.3·0.11 ≈ 0.12，在纸盒里
    s.step({spill({0.08, 0.0}, 5e-7, 0.3)}, kRest, kDt, p, w, st, StainParams{}, true);
    CHECK(s.alive() == 5);  // 0.5 mL ÷ 0.1 mL
    drain(s, kRest, p, w, st);
    CHECK(s.trayVolume() == doctest::Approx(5e-7));
    CHECK(st.volume() == 0.0);
    // 一次洒 5 mL：按体积要拆 50 滴，被 maxPerEvent 截到 12 滴
    s.step({spill({0.0, -0.08}, 5e-6, 0.3)}, kRest, kDt, p, w, st, StainParams{}, true);
    CHECK(s.alive() == 12);
}

TEST_CASE("飞溅：toStain = false 时液滴只是画面，湿痕不动") {
    const SplashWorld w = world();
    Splash s;
    s.reset();
    Stain st = makeStain();
    const SplashParams p = plain();
    s.step({spill({0.0, -0.08}, 1e-7, 0.3)}, kRest, kDt, p, w, st, StainParams{}, false);
    for (int i = 0; i < 60; ++i) s.step({}, kRest, kDt, p, w, st, StainParams{}, false);
    CHECK(s.alive() == 0);
    CHECK(s.landedVolume() == doctest::Approx(1e-7));
    CHECK(st.volume() == 0.0);
}

TEST_CASE("飞溅：同一段碗沿的小股溢出先攒着，攒够一滴才出一滴；停了就把零头放出去") {
    const SplashWorld w = world();
    SplashParams p = plain();  // 0.1 mL 一滴
    Splash s;
    s.reset();
    Stain st = makeStain();
    // 同一个扇区里的三根管道，每步各流 0.01 mL（一步一共 0.03 mL），连流 10 步 = 0.3 mL
    for (int i = 0; i < 10; ++i) {
        std::vector<Event> ev = {spill({0.0, -0.08}, 1e-8, 0.3), spill({0.003, -0.08}, 1e-8, 0.3),
                                 spill({-0.003, -0.08}, 1e-8, 0.3)};
        s.step(ev, kRest, kDt, p, w, st, StainParams{}, true);
        REQUIRE(ledgerError(s) < 1e-18);
    }
    // 每个事件都出一滴的话会有 30 滴；攒着的话 0.3 mL ÷ 0.1 mL = 3 滴（可能剩一点零头）
    CHECK(s.spawned() <= 3);
    CHECK(s.spawned() >= 2);
    // 停了一步：零头一次放完，扇区里不再有汤
    s.step({}, kRest, kDt, p, w, st, StainParams{}, true);
    CHECK(s.pendingVolume() < 1e-13);
    drain(s, kRest, p, w, st);
    CHECK(st.volume() == doctest::Approx(3e-8 * 10));
    CHECK(ledgerError(s) < 1e-18);
}

TEST_CASE("飞溅：液团大小在 [blobMin, blobMax] 里按对数均匀分布（D085）") {
    const SplashWorld w = world();
    SplashParams p = plain();
    p.blobMin = 0.3e-6;
    p.blobMax = 2.0e-6;
    p.maxPerEvent = 64;
    p.maxParticles = 4000;
    Splash s;
    s.reset();
    Stain st = makeStain();
    // 一直往同一段碗沿灌汤（每步 1 mL），不停：每团都是攒满 target 才出的，大小就是抽到的那个
    const double gm = std::sqrt(p.blobMin * p.blobMax);  // 几何平均：对数均匀分布的中位数
    int below = 0, total = 0;
    for (int i = 0; i < 400; ++i) {
        s.step({spill({0.0, -0.08}, 1e-6, 0.3)}, kRest, kDt, p, w, st, StainParams{}, true);
        for (const auto& q : s.particles()) {
            if (q.generation != 0 || q.age > kDt * 1.0001) continue;  // 只看这一步新出的液团
            REQUIRE(q.volume >= p.blobMin * (1.0 - 1e-9));
            REQUIRE(q.volume <= p.blobMax * (1.0 + 1e-9));
            below += q.volume < gm;
            ++total;
        }
        REQUIRE(ledgerError(s) < 1e-15);
    }
    REQUIRE(total > 200);
    // 一半在几何平均以下（体积上均匀分布的话只有 (gm − min)/(max − min) ≈ 28%）
    CHECK(below / static_cast<double>(total) == doctest::Approx(0.5).epsilon(0.15));
}

TEST_CASE("飞溅：大团落地溅得多，小团溅得少；有上限") {
    const SplashWorld w = world();
    auto children = [&](double vol, int crownMax) {
        SplashParams p = plain();
        p.blobMin = p.blobMax = vol;
        p.crownMax = crownMax;
        p.crownDrop = 0.02e-6;
        p.crownFraction = 0.2;
        Splash s;
        s.reset();
        Stain st = makeStain();
        s.step({spill({0.0, -0.08}, vol, 0.2)}, kRest, kDt, p, w, st, StainParams{}, true);
        drain(s, kRest, p, w, st);
        REQUIRE(ledgerError(s) < 1e-18);
        CHECK(st.volume() == doctest::Approx(vol));
        return s.spawned() - s.blobsSpawned();
    };
    CHECK(children(0.3e-6, 10) == 3);   // 0.3 mL × 20% ÷ 0.02 mL
    CHECK(children(1.0e-6, 10) == 10);  // 1 mL → 10 颗
    CHECK(children(2.0e-6, 10) == 10);  // 2 mL 按体积要 20 颗，被 crownMax 截住
    CHECK(children(0.01e-6, 10) == 1);  // 很小的团也至少溅 1 颗
}

TEST_CASE("飞溅：落地摊开的直径（Clanet：D_max ≈ 0.9·We^¼·D₀）") {
    const double V = 1e-6, v = 1.1, sigma = 0.05;
    const double d0 = std::cbrt(6.0 * V / 3.14159265358979);
    const double we = 1000.0 * v * v * d0 / sigma;
    CHECK(Splash::spreadDiameter(V, v, sigma) == doctest::Approx(0.9 * std::pow(we, 0.25) * d0));
    CHECK(Splash::spreadDiameter(V, v, sigma) == doctest::Approx(0.046).epsilon(0.05));  // 1 mL 摊开约 4.6 cm
    CHECK(Splash::spreadDiameter(V, 2.0, sigma) > Splash::spreadDiameter(V, 1.0, sigma));  // 砸得越快摊得越开
    CHECK(Splash::spreadDiameter(V, v, 0.03) > Splash::spreadDiameter(V, v, 0.07));    // 表面张力越小越开
    CHECK(Splash::spreadDiameter(V, 0.0, sigma) == doctest::Approx(d0));                 // 轻轻放下：不比自己小
}
