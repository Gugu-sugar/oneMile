#include <doctest/doctest.h>

#include "core/cli.h"
#include "core/fixed_step.h"
#include "core/input.h"

using namespace core;

TEST_CASE("固定步长：1 秒真实时间约走 120 步，与帧率无关") {
    for (double fps : {30.0, 60.0, 144.0, 1000.0}) {
        FixedStepClock clock;
        long long total = 0;
        const int frames = static_cast<int>(fps);
        for (int i = 0; i < frames; ++i) total += clock.advance(1.0 / fps);
        // 浮点累加可能差最后一步
        CHECK(total >= 119);
        CHECK(total <= 120);
        CHECK(clock.alpha() >= 0.0);
        CHECK(clock.alpha() < 1.0);
    }
}

TEST_CASE("固定步长：卡顿时单帧最多补 kMaxStepsPerFrame 步，多余时间丢弃") {
    FixedStepClock clock;
    CHECK(clock.advance(1.0) == kMaxStepsPerFrame);
    CHECK(clock.alpha() < 1.0);
    CHECK(clock.droppedTime() > 0.9);
    // 恢复正常后照常推进
    CHECK(clock.advance(kPhysicsDt) == 1);
}

TEST_CASE("InputTracker：pressed 只在刚按下的那一步为真") {
    InputTracker t;
    const KeyBits r = keyBit(Key::Restart);
    CHECK(t.next(0).pressed == 0);
    auto s = t.next(r);
    CHECK(s.isDown(Key::Restart));
    CHECK(s.wasPressed(Key::Restart));
    s = t.next(r);  // 一帧走两步：第二步不应再次触发
    CHECK(s.isDown(Key::Restart));
    CHECK_FALSE(s.wasPressed(Key::Restart));
    t.next(0);
    CHECK(t.next(r).wasPressed(Key::Restart));  // 松开再按，又触发
}

TEST_CASE("按键名与格式化") {
    CHECK(formatKeys(0) == "-");
    CHECK(formatKeys(keyBit(Key::Throttle) | keyBit(Key::HardBrake)) == "W SPACE");
    Key k;
    CHECK(keyFromName("TAB", k));
    CHECK(k == Key::LookBox);
    CHECK_FALSE(keyFromName("Q", k));
    // T013：Enter 追加在末尾，旧键的位号不变
    CHECK(keyFromName("ENTER", k));
    CHECK(k == Key::NextOrder);
    CHECK(static_cast<int>(Key::NextOrder) == 8);
    CHECK(keyBit(Key::Restart) == (1u << 6));
    CHECK(formatKeys(keyBit(Key::NextOrder) | keyBit(Key::Restart)) == "R ENTER");
}

TEST_CASE("命令行解析") {
    CliArgs a;
    std::string err;
    const char* ok[] = {"delivery", "--scene", "sandbox", "--steps", "1200", "--fps-cap", "30", "--hidden"};
    REQUIRE(parseCli(8, ok, a, err));
    CHECK(a.steps == 1200);
    CHECK(a.fpsCap == 30);
    CHECK(a.hidden);

    CliArgs b;
    const char* shot[] = {"delivery", "--screenshot", "x.png"};
    REQUIRE(parseCli(3, shot, b, err));
    CHECK(b.frames == 60);  // 只给截图时默认 60 帧

    CliArgs c;
    const char* bad[] = {"delivery", "--steps", "abc"};
    CHECK_FALSE(parseCli(3, bad, c, err));
    const char* unknown[] = {"delivery", "--foo"};
    CHECK_FALSE(parseCli(2, unknown, c, err));
}

TEST_CASE("命令行 --set：组.名=数值，可多次；格式不对就报错（Q40）") {
    std::string err;
    CliArgs a;
    const char* ok[] = {"delivery", "--set", "cars.enabled=0", "--set", "ride.crash_time=-2.5"};
    REQUIRE(parseCli(5, ok, a, err));
    REQUIRE(a.sets.size() == 2);
    CHECK(a.sets[0].first == "cars.enabled");
    CHECK(a.sets[0].second == 0.0);
    CHECK(a.sets[1].first == "ride.crash_time");
    CHECK(a.sets[1].second == -2.5);
    for (const char* bad : {"cars.enabled", "carsenabled=1", ".x=1", "cars.=1", "cars.enabled=abc", "a=1.5"}) {
        CliArgs b;
        const char* argv[] = {"delivery", "--set", bad};
        CHECK_MESSAGE(!parseCli(3, argv, b, err), bad);
    }
}
