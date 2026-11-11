#include <doctest/doctest.h>

#include <sstream>

#include "core/fixed_step.h"
#include "core/metrics.h"
#include "core/replay.h"
#include "game/scenes/sandbox.h"

using namespace core;

TEST_CASE("回放文件：手写脚本能被正确解析") {
    std::istringstream in(
        "# 注释\n"
        "{\"format\":\"delivery-replay\",\"version\":1,\"scene\":\"sandbox\",\"tuningHash\":\"\"}\n"
        "0 W\n"
        "240 S SPACE\n"
        "480 -\n"
        "600 END\n");
    ReplayReader r;
    std::string err;
    REQUIRE_MESSAGE(r.load(in, err), err);
    CHECK(r.header().scene == "sandbox");
    CHECK(r.endStep() == 600);
    CHECK(r.downAt(0) == keyBit(Key::Throttle));
    CHECK(r.downAt(239) == keyBit(Key::Throttle));
    CHECK(r.downAt(240) == (keyBit(Key::Brake) | keyBit(Key::HardBrake)));
    CHECK(r.downAt(500) == 0);
}

TEST_CASE("回放文件：写出再读回，每一步都一致") {
    std::ostringstream out;
    writeReplayHeader(out, ReplayHeader{1, "sandbox", "abc"});
    KeyBits seq[1000];
    KeyBits last = 0xFFFF;
    for (int i = 0; i < 1000; ++i) {
        seq[i] = static_cast<KeyBits>(((i / 37) * 2654435761u >> 7) & 0xFF);  // 伪随机但确定
        if (seq[i] != last) writeReplayEvent(out, i, seq[i]);
        last = seq[i];
    }
    writeReplayEnd(out, 1000);

    std::istringstream in(out.str());
    ReplayReader r;
    std::string err;
    REQUIRE_MESSAGE(r.load(in, err), err);
    CHECK(r.header().tuningHash == "abc");
    for (int i = 0; i < 1000; ++i) CHECK(r.downAt(i) == seq[i]);
}

TEST_CASE("回放文件：格式错误要报出行号") {
    ReplayReader r;
    std::string err;
    std::istringstream noHeader("0 W\n");
    CHECK_FALSE(r.load(noHeader, err));
    std::istringstream badKey("{\"format\":\"delivery-replay\",\"version\":1}\n0 Q\n");
    CHECK_FALSE(r.load(badKey, err));
    CHECK(err.find("第 2 行") != std::string::npos);
    std::istringstream backwards("{\"format\":\"delivery-replay\",\"version\":1}\n10 W\n5 -\n");
    CHECK_FALSE(r.load(backwards, err));
}

TEST_CASE("确定性：同样的输入序列，sandbox 的结果逐位相同") {
    game::SandboxScene a, b;
    InputTracker ta, tb;
    for (int i = 0; i < 2000; ++i) {
        const KeyBits down = static_cast<KeyBits>((i % 300 < 200 ? keyBit(Key::Throttle) : 0) |
                                                  (i % 170 < 60 ? keyBit(Key::Left) : 0) |
                                                  (i % 500 > 460 ? keyBit(Key::HardBrake) : 0));
        a.fixedUpdate(ta.next(down), kPhysicsDt);
        b.fixedUpdate(tb.next(down), kPhysicsDt);
    }
    Metrics ma, mb;  // 未 open：只用来收集数值
    a.registerMetrics(ma);
    b.registerMetrics(mb);
    a.writeMetrics(ma);
    b.writeMetrics(mb);
    REQUIRE(ma.values().size() == mb.values().size());
    CHECK(ma.values()[3] > 0.0);  // 速度不为 0，说明真的跑起来了
    for (size_t i = 0; i < ma.values().size(); ++i) CHECK(ma.values()[i] == mb.values()[i]);  // 逐位相等
}
