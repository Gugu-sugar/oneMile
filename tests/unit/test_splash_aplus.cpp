#include <doctest/doctest.h>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>
#include "box/splash.h"

namespace {
box::SplashWorld aWorld() { box::SplashWorld w; w.hasTray = false; return w; }
box::Stain aStain() { box::Stain s; s.reset(0.2, 0.086, 0.061); return s; }
double error(const box::Splash& s) {
    return s.emittedVolume() - s.pendingVolume() - s.airVolume() - s.landedVolume() - s.trayVolume() - s.fallbackVolume();
}
glm::dvec3 momentum(const std::vector<box::SplashParticle>& ps) {
    glm::dvec3 v(0.0); for (const auto& q : ps) v += q.volume * q.vel; return v;
}
}
TEST_CASE("Aplus: unequal masses exchange momentum and separate coincident particles") {
    box::SplashParams p;
    std::vector<box::SplashParticle> ps(2);
    ps[0].volume = 1e-8; ps[1].volume = 5e-8;
    ps[0].vel = {0.1, 0.2, 0.3}; ps[1].vel = {-0.2, 0.4, 0.1};
    const auto before = momentum(ps);
    box::Splash::relaxVelocities(ps, p, 1.0/120.0);
    CHECK(glm::length(momentum(ps) - before) < 1e-20);
    CHECK(ps[0].vel.x < 0.1);
    CHECK(ps[1].vel.x > -0.2);
    CHECK(std::isfinite(ps[0].vel.x));
}
TEST_CASE("Aplus: isolated spray is ballistic and per-particle velocity correction is bounded") {
    box::SplashParams p;
    p.maxNeighborDv = 0.001;
    std::vector<box::SplashParticle> ps(40);
    for (size_t i=0; i<ps.size(); ++i) {
        ps[i].volume = (i+1)*1e-9; ps[i].pos.x = static_cast<double>(i)*1e-5;
    }
    ps.back().generation = 1; ps.back().vel = {2,3,4};
    const auto before = momentum(ps);
    box::Splash::relaxVelocities(ps, p, 1.0/120.0);
    for (size_t i=0; i+1<ps.size(); ++i) CHECK(glm::length(ps[i].vel) <= 0.00100000001);
    CHECK(ps.back().vel == glm::dvec3(2,3,4));
    CHECK(glm::length(momentum(ps)-before) < 1e-20);
}
TEST_CASE("Aplus: a crowded pair elsewhere does not throttle a separate cluster (per-pair cap, D087)") {
    // B 簇：两个点在内聚范围里。单独算一次，再和一个挤成一团的 A 簇（重合点，排斥很大）放在一起算一次：
    // B 拿到的修正必须完全一样（旧版全体共用一个缩放因子，A 一挤，B 的修正就被一起压小）
    box::SplashParams p;
    std::vector<box::SplashParticle> b(2);
    b[0].volume = b[1].volume = 2.7e-8;
    b[0].pos = {0.10, 0.0, 0.0}; b[1].pos = {0.104, 0.0, 0.0};
    b[0].vel = {0.0, 0.0, 0.0}; b[1].vel = {0.0, -0.3, 0.0};
    auto alone = b;
    box::Splash::relaxVelocities(alone, p, 1.0/120.0);
    std::vector<box::SplashParticle> both(6);
    for (int i = 0; i < 4; ++i) { both[i].volume = 2.7e-8; both[i].pos = {-0.1, 0.0, 1e-5 * i}; }
    both[4] = b[0]; both[5] = b[1];
    const auto before = momentum(both);
    box::Splash::relaxVelocities(both, p, 1.0/120.0);
    CHECK(both[4].vel == alone[0].vel);
    CHECK(both[5].vel == alone[1].vel);
    CHECK(glm::length(alone[0].vel) > 0.0);  // B 确实有修正（不是两边都是 0 才相等）
    CHECK(glm::length(momentum(both) - before) < 1e-20);
    for (const auto& q : both) CHECK(glm::length(q.vel - glm::dvec3(0.0)) < 0.3 + p.maxNeighborDv + 1e-12);
}
TEST_CASE("Aplus: crown droplets follow crown_drop_ml on average even when samples are smaller (D087)") {
    // 一个点 0.027 mL，期望溅起 0.2 × 0.027 / 0.02 = 0.27 颗：大约四分之一的点溅 1 颗约 0.02 mL 的液滴，其余不溅。
    // 旧版钳到至少 1 颗，每个点恰好溅 1 颗 0.0054 mL，crown_drop_ml 调了也没用
    box::SplashParams p; p.continuous = true; p.maxParticles = 100000;
    box::SplashWorld w = aWorld(); w.rimTopY = 0.15;  // 碗沿抬高，落地速度超过 crownSpeed
    box::Splash s; auto st = aStain();
    const int steps = 400;
    for (int k = 0; k < steps; ++k) {
        const double th = 0.37 * k;
        std::vector<box::SoupSwe::SpillEvent> ev{{{0.08*std::cos(th), 0.08*std::sin(th)}, {1,0}, 0.027e-6, 0.3}};
        s.step(ev, {0,-9.81,0}, 1.0/120.0, p, w, st, {}, true);
    }
    for (int k = 0; k < 200; ++k) s.step({}, {0,-9.81,0}, 1.0/120.0, p, w, st, {}, true);
    REQUIRE(s.alive() == 0);
    const long long crowns = s.spawned() - s.blobsSpawned();
    CHECK(s.blobsSpawned() == steps);
    CHECK(crowns > steps / 8);       // 期望 0.27 × 400 = 108 颗
    CHECK(crowns < steps / 2);
    CHECK(std::abs(error(s)) < 1e-16);
    // 把 crown_drop_ml 调小一半，颗数应该大约翻倍：参数确实起作用
    box::SplashParams p2 = p; p2.crownDrop = 0.01e-6;
    box::Splash s2; auto st2 = aStain();
    for (int k = 0; k < steps; ++k) {
        const double th = 0.37 * k;
        std::vector<box::SoupSwe::SpillEvent> ev{{{0.08*std::cos(th), 0.08*std::sin(th)}, {1,0}, 0.027e-6, 0.3}};
        s2.step(ev, {0,-9.81,0}, 1.0/120.0, p2, w, st2, {}, true);
    }
    for (int k = 0; k < 200; ++k) s2.step({}, {0,-9.81,0}, 1.0/120.0, p2, w, st2, {}, true);
    const long long crowns2 = s2.spawned() - s2.blobsSpawned();
    CHECK(crowns2 > crowns * 3 / 2);
    // crown_max = 0 时一颗都不溅
    box::SplashParams p3 = p; p3.crownMax = 0;
    box::Splash s3; auto st3 = aStain();
    std::vector<box::SoupSwe::SpillEvent> ev{{{0.08, 0.0}, {1,0}, 0.027e-6, 0.3}};
    s3.step(ev, {0,-9.81,0}, 1.0/120.0, p3, w, st3, {}, true);
    for (int k = 0; k < 200; ++k) s3.step({}, {0,-9.81,0}, 1.0/120.0, p3, w, st3, {}, true);
    CHECK(s3.spawned() == s3.blobsSpawned());
}
TEST_CASE("Aplus: samples of one event are not ordered the same along the rim and in time (D087)") {
    // 一条事件拆成 n 个点：沿碗沿的位置分层，出发时刻独立随机。旧版两者同序，第 k 个点既在弧上第 k 份、
    // 又飞得第 k 远，排成一条斜线。这里检查「沿弧的顺序」和「这一步里飞出多远的顺序」不再完全一致
    box::SplashParams p; p.continuous = true; p.crownMax = 0; p.sourceWidth = 0.02;
    box::Splash s; auto st = aStain();
    box::SoupSwe::SpillEvent e{{0.08, 0.0}, {1,0}, 0.27e-6, 0.5};  // 10 个点
    s.step({e}, {0,-9.81,0}, 1.0/120.0, p, aWorld(), st, {}, true);
    REQUIRE(s.alive() == 10);
    std::vector<std::pair<double,double>> angleDist;
    for (const auto& q : s.particles())
        angleDist.push_back({std::atan2(q.prevPos.z, q.prevPos.x), glm::length(glm::dvec2(q.pos.x, q.pos.z)) - 0.086});
    std::sort(angleDist.begin(), angleDist.end());
    int inversions = 0;
    for (size_t i = 0; i + 1 < angleDist.size(); ++i) inversions += angleDist[i+1].second < angleDist[i].second;
    CHECK(inversions > 0);
    CHECK(inversions < 9);
    // 位置仍在这条事件代表的那段弧里
    for (const auto& ad : angleDist) CHECK(std::abs(ad.first) <= 0.5 * 0.02 / 0.086 + 1e-12);
}
TEST_CASE("Aplus: emission keeps continuous rim positions instead of sector centers") {
    box::SplashParams p; p.continuous = true; p.crownMax = 0;
    p.sourceWidth = 0.0;  // 只看「不量化到扇区中心」：一条事件只出一个点时它就在事件的位置上
    box::Splash a, b; auto sa=aStain(), sb=aStain();
    const double angle=0.011;
    box::SoupSwe::SpillEvent e{{0.08,0}, {1,0}, 1e-8, 0.0};
    a.step({e},{0,0,0},1.0/120.0,p,aWorld(),sa,{},true);
    e.pos={0.08*std::cos(angle),0.08*std::sin(angle)};
    b.step({e},{0,0,0},1.0/120.0,p,aWorld(),sb,{},true);
    REQUIRE(a.alive()==1); REQUIRE(b.alive()==1);
    CHECK(std::atan2(b.particles()[0].pos.z,b.particles()[0].pos.x)==doctest::Approx(angle));
    CHECK(a.particles()[0].sector==-1);
    CHECK(std::abs(error(a))<1e-18);
}
TEST_CASE("Aplus: volume ledger and capacity survive sustained flow and reset is deterministic") {
    for (int capacity : {12, 4000}) {
        box::SplashParams p; p.continuous=true; p.maxParticles=capacity;
        box::Splash a,b; auto sa=aStain(), sb=aStain();
        const glm::dvec3 g(1.0,-9.81,0.5);
        for (int frame=0; frame<120; ++frame) {
            std::vector<box::SoupSwe::SpillEvent> events;
            if(frame<20) for(int k=0;k<5;++k) {
                const double th=0.7+0.017*k;
                events.push_back({{0.08*std::cos(th),0.08*std::sin(th)}, {1,0}, 0.08e-6, 0.3});
            }
            a.step(events,g,1.0/120.0,p,aWorld(),sa,{},true);
            b.step(events,g,1.0/120.0,p,aWorld(),sb,{},true);
            CHECK(a.alive()<=capacity);
            CHECK(std::abs(error(a))<1e-16);
            REQUIRE(a.alive()==b.alive());
            for(size_t i=0;i<a.particles().size();++i) {
                CHECK(a.particles()[i].pos==b.particles()[i].pos);
                CHECK(a.particles()[i].vel==b.particles()[i].vel);
            }
        }
        CHECK(a.alive()==0);
        CHECK(sa.volume()==doctest::Approx(a.landedVolume()+a.fallbackVolume()).epsilon(1e-10));
        a.reset(); CHECK(a.alive()==0); CHECK(a.emittedVolume()==0);
    }
}
