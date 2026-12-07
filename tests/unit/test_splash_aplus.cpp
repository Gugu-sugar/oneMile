#include <doctest/doctest.h>
#include <cmath>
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
TEST_CASE("Aplus: isolated spray is ballistic and global velocity correction is bounded") {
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
TEST_CASE("Aplus: emission keeps continuous rim positions instead of sector centers") {
    box::SplashParams p; p.continuous = true; p.crownMax = 0;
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
