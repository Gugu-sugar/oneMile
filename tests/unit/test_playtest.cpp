#include <doctest/doctest.h>

#include "core/cli.h"
#include "game/playtest_rounds.h"

using game::RoundRules;
using game::RoundSample;
using game::RoundTracker;

namespace {

constexpr double kDt = 1.0 / 120.0;

// 以恒定车速骑 seconds 秒
void ride(RoundTracker& t, const RoundRules& r, double speed, double seconds, double soup = 1.0, double fries = 1.0) {
    const int steps = static_cast<int>(seconds * 120.0 + 0.5);
    for (int i = 0; i < steps; ++i) t.step(r, RoundSample{speed, soup, fries}, kDt);
}

RoundRules shortRules() {
    RoundRules r;
    r.targetDistance = 100.0;
    r.targetTime = 15.0;
    r.stopSpeed = 0.3;
    return r;
}

}  // namespace

TEST_CASE("试玩计分：车没动不开始计时") {
    RoundTracker t;
    ride(t, shortRules(), 0.0, 5.0);
    CHECK_FALSE(t.started());
    CHECK(t.current().time == doctest::Approx(0.0));
}

TEST_CASE("试玩计分：骑满里程但没停稳不算完成") {
    RoundTracker t;
    const auto r = shortRules();
    ride(t, r, 10.0, 12.0);
    CHECK(t.current().distance > r.targetDistance);
    CHECK_FALSE(t.current().finished);
}

TEST_CASE("试玩计分：骑满里程并停稳后成绩锁定") {
    RoundTracker t;
    const auto r = shortRules();
    ride(t, r, 10.0, 11.0, 0.8, 0.9);
    ride(t, r, 0.0, 0.1, 0.7, 0.6);
    REQUIRE(t.current().finished);
    CHECK(t.current().onTime);
    CHECK(t.current().soup == doctest::Approx(0.7));
    CHECK(t.current().fries == doctest::Approx(0.6));

    // 完成后继续骑、继续洒，都不影响本局成绩
    const double lockedTime = t.current().time;
    ride(t, r, 10.0, 5.0, 0.1, 0.1);
    CHECK(t.current().time == doctest::Approx(lockedTime));
    CHECK(t.current().soup == doctest::Approx(0.7));
}

TEST_CASE("试玩计分：超过目标用时标记为超时") {
    RoundTracker t;
    const auto r = shortRules();
    ride(t, r, 5.0, 21.0);
    ride(t, r, 0.0, 0.1);
    REQUIRE(t.current().finished);
    CHECK_FALSE(t.current().onTime);
}

TEST_CASE("试玩计分：倒车的里程按绝对值累计") {
    RoundTracker t;
    ride(t, shortRules(), -2.0, 2.0);
    CHECK(t.current().distance == doctest::Approx(4.0));
}

TEST_CASE("试玩计分：按 R 归档成绩并进入下一局") {
    RoundTracker t;
    const auto r = shortRules();
    ride(t, r, 5.0, 4.0, 0.5, 0.75);
    t.restart();
    REQUIRE(t.history().size() == 1);
    CHECK(t.history()[0].index == 1);
    CHECK_FALSE(t.history()[0].finished);
    CHECK(t.history()[0].soup == doctest::Approx(0.5));
    CHECK(t.current().index == 2);
    CHECK(t.current().distance == doctest::Approx(0.0));
    CHECK_FALSE(t.started());
}

TEST_CASE("试玩计分：几乎没动就按 R 不算一局") {
    RoundTracker t;
    const auto r = shortRules();
    t.restart();
    ride(t, r, 1.0, 0.5);
    t.restart();
    CHECK(t.history().empty());
    CHECK(t.current().index == 1);
}

TEST_CASE("试玩模式默认值：进试玩场景并自动录制") {
    core::CliArgs a;
    core::applyPlaytestDefaults(a, "20261118_120000");
    CHECK(a.scene == "playtest");
    CHECK(a.record == "out/playtest_20261118_120000.txt");
}

TEST_CASE("试玩模式默认值：回放时不录制，显式指定的场景和录制路径不被覆盖") {
    core::CliArgs replaying;
    replaying.replay = "x.txt";
    core::applyPlaytestDefaults(replaying, "t");
    CHECK(replaying.record.empty());

    core::CliArgs custom;
    custom.scene = "ride_flat";
    custom.record = "mine.txt";
    core::applyPlaytestDefaults(custom, "t");
    CHECK(custom.scene == "ride_flat");
    CHECK(custom.record == "mine.txt");
}
