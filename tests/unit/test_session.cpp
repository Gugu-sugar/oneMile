#include <doctest/doctest.h>

#include "game/session.h"

using game::Session;
using game::SessionRules;
using game::SessionSample;

namespace {

constexpr double kDt = 1.0 / 120.0;

void run(Session& s, const SessionRules& r, const SessionSample& x, double seconds) {
    const int steps = static_cast<int>(seconds * 120.0 + 0.5);
    for (int i = 0; i < steps; ++i) s.step(r, x, kDt);
}
SessionSample moving() { return {false, 8.0, 1.0, 1.0}; }
SessionSample stoppedInRing(double soup = 1.0, double fries = 1.0) { return {true, 0.1 / 3.6, soup, fries}; }

}  // namespace

TEST_CASE("一单：卡片 3 秒内计时不走、车被按住") {
    const SessionRules r;
    Session s;
    s.restart(120.0);
    CHECK(s.phase() == Session::Phase::Card);
    CHECK(s.holdsVehicle());
    run(s, r, moving(), 2.99);
    CHECK(s.phase() == Session::Phase::Card);
    CHECK(s.time() == 0.0);
    run(s, r, moving(), 0.02);
    CHECK(s.phase() == Session::Phase::Riding);
    CHECK_FALSE(s.holdsVehicle());
}

TEST_CASE("一单：光圈里停稳 0.5 秒才算送达") {
    const SessionRules r;
    Session s;
    s.restart(120.0);
    run(s, r, moving(), 3.0);
    run(s, r, moving(), 10.0);
    CHECK(s.time() == doctest::Approx(10.0).epsilon(0.002));

    SUBCASE("穿过光圈不停：不算") {
        run(s, r, {true, 8.0, 1.0, 1.0}, 2.0);
        CHECK(s.phase() == Session::Phase::Riding);
    }
    SUBCASE("停了 0.4 秒又走：不算，重新计") {
        run(s, r, stoppedInRing(), 0.4);
        run(s, r, {true, 2.0, 1.0, 1.0}, 0.1);
        CHECK(s.holdTime() == 0.0);
        run(s, r, stoppedInRing(), 0.4);
        CHECK(s.phase() == Session::Phase::Riding);
    }
    SUBCASE("光圈外停稳：不算") {
        run(s, r, {false, 0.0, 1.0, 1.0}, 2.0);
        CHECK(s.phase() == Session::Phase::Riding);
    }
    SUBCASE("停稳够了：送达，成绩锁定") {
        run(s, r, stoppedInRing(0.8, 0.5), 0.5);
        REQUIRE(s.phase() == Session::Phase::Settled);
        CHECK(s.holdsVehicle());
        const auto res = s.result();
        CHECK(res.timeS == doctest::Approx(10.5).epsilon(0.002));
        CHECK(res.integrity == doctest::Approx(0.65));
        CHECK_FALSE(res.late());
        // 结算后再怎么动，成绩不变
        run(s, r, stoppedInRing(0.1, 0.1), 3.0);
        CHECK(s.result().integrity == doctest::Approx(0.65));
        CHECK(s.result().timeS == doctest::Approx(res.timeS));
    }
}

TEST_CASE("一单：超时和重开") {
    const SessionRules r;
    Session s;
    s.restart(5.0);
    CHECK(s.restarts() == 0);
    run(s, r, moving(), 3.0 + 6.0);
    run(s, r, stoppedInRing(), 0.5);
    REQUIRE(s.phase() == Session::Phase::Settled);
    CHECK(s.result().late());
    s.restart(5.0);
    CHECK(s.restarts() == 1);
    CHECK(s.phase() == Session::Phase::Card);
    CHECK(s.time() == 0.0);
    CHECK(s.holdTime() == 0.0);
}

TEST_CASE("一单（T026）：超时满 60 秒订单取消，差一点不取消") {
    SessionRules r;
    r.cancelS = 60.0;
    Session s;
    s.restart(10.0);
    run(s, r, moving(), 3.0);           // 卡片
    run(s, r, moving(), 10.0 + 59.99);  // 时限 + 59.99 s
    CHECK(s.phase() == Session::Phase::Riding);
    run(s, r, moving(), 0.01);  // 再走 1 步多一点 → 满 60 s
    REQUIRE(s.phase() == Session::Phase::Settled);
    CHECK(s.result().canceled);
    CHECK(s.result().late());
    CHECK(s.result().timeS == doctest::Approx(70.0).epsilon(1e-3));
}

TEST_CASE("一单（T026）：默认不取消（T013 旧流程）；送达那一步不算取消") {
    const SessionRules r;  // cancelS 默认极大
    Session s;
    s.restart(1.0);
    run(s, r, moving(), 3.0 + 200.0);
    CHECK(s.phase() == Session::Phase::Riding);

    SessionRules r2;
    r2.cancelS = 0.5;  // 停稳要 0.5 s，和取消在同一步到
    Session t;
    t.restart(0.0);
    run(t, r2, moving(), 3.0);
    run(t, r2, stoppedInRing(), 0.5);
    REQUIRE(t.phase() == Session::Phase::Settled);
    CHECK_FALSE(t.result().canceled);
}

TEST_CASE("一单（T026）：场景给的完好度优先于汤和薯条的平均") {
    const SessionRules r;
    Session s;
    s.restart(100.0);
    run(s, r, moving(), 3.0);
    SessionSample x = stoppedInRing(0.2, 0.4);
    x.integrity = 0.9;
    run(s, r, x, 0.5);
    REQUIRE(s.phase() == Session::Phase::Settled);
    CHECK(s.result().integrity == doctest::Approx(0.9));
}
