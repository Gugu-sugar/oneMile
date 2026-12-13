#include <doctest/doctest.h>

#include <cmath>
#include <string>
#include <vector>

#include "box/food.h"
#include "game/rider_rig.h"
#include "game/run.h"
#include "game/scoring.h"
#include "game/session.h"
#include "ui/layout.h"

using namespace game;

namespace {

SessionResult makeResult(double integ, double timeS, double limitS, bool canceled = false) {
    SessionResult r;
    r.integrity = integ;
    r.timeS = timeS;
    r.limitS = limitS;
    r.canceled = canceled;
    return r;
}

ScoreParams defP() { return ScoreParams{}; }

}  // namespace

// ---- 收入边界 ----

TEST_CASE("T027 计分：完好度 89.9% / 90% 边界与提前奖励") {
    const auto p = defP();
    // 90% 整加小费，89.9% 不加不扣
    CHECK(calcOrderScore(p, makeResult(0.90, 100.0, 100.0)).income == doctest::Approx(13.0));
    CHECK(calcOrderScore(p, makeResult(0.899, 100.0, 100.0)).income == doctest::Approx(10.0));
    // 提前 20 s = 2 档 × 0.5 = +1.0
    const auto s = calcOrderScore(p, makeResult(0.95, 100.0, 120.0));
    CHECK(s.income == doctest::Approx(14.0));
    CHECK(s.integrityDelta == doctest::Approx(3.0));
    CHECK(s.timeDelta == doctest::Approx(1.0));
    CHECK(s.stars == 5);
}

TEST_CASE("T027 计分：完好度 59.9% / 60% 和 29.9% / 30% 边界") {
    const auto p = defP();
    CHECK(calcOrderScore(p, makeResult(0.60, 100.0, 100.0)).income == doctest::Approx(10.0));
    CHECK(calcOrderScore(p, makeResult(0.599, 100.0, 100.0)).income == doctest::Approx(5.0));
    const auto mid = calcOrderScore(p, makeResult(0.30, 100.0, 100.0));
    CHECK(mid.income == doctest::Approx(5.0));
    CHECK_FALSE(mid.rejected);
    CHECK(mid.stars == 2);
    const auto rej = calcOrderScore(p, makeResult(0.299, 100.0, 100.0));
    CHECK(rej.income == doctest::Approx(0.0));
    CHECK(rej.rejected);
    CHECK(rej.stars == 1);
}

TEST_CASE("T027 计分：提前 9.9 s / 10 s 边界与封顶 3 元") {
    const auto p = defP();
    CHECK(calcOrderScore(p, makeResult(0.95, 90.1, 100.0)).income == doctest::Approx(13.0));
    CHECK(calcOrderScore(p, makeResult(0.95, 90.0, 100.0)).income == doctest::Approx(13.5));
    CHECK(calcOrderScore(p, makeResult(0.95, 30.0, 100.0)).income == doctest::Approx(16.0));  // +3 封顶
}

TEST_CASE("T027 计分：超时 9.9 s / 10 s、59.9 s / 60 s 取消边界与最低 0 元") {
    const auto p = defP();
    CHECK(calcOrderScore(p, makeResult(0.90, 109.9, 100.0)).income == doctest::Approx(13.0));
    CHECK(calcOrderScore(p, makeResult(0.90, 110.0, 100.0)).income == doctest::Approx(12.0));
    // 超时 59.9 s 未取消：扣 5 档（-5 元）→ 13 - 5 = 8 元
    CHECK(calcOrderScore(p, makeResult(0.90, 159.9, 100.0, false)).income == doctest::Approx(8.0));
    // 超时 60 s 取消（Session 规则校验 + 计分为 0）
    Session ses;
    SessionRules rules;
    rules.cardS = 0.0;
    rules.cancelS = 60.0;
    ses.restart(100.0);
    SessionSample x;
    x.integrity = 0.95;
    ses.step(rules, x, 0.01);  // 离开卡片进入骑行
    ses.step(rules, x, 159.9);
    CHECK(ses.phase() == Session::Phase::Riding);
    ses.step(rules, x, 0.2);   // 超过 limit + 60
    CHECK(ses.phase() == Session::Phase::Settled);
    CHECK(ses.result().canceled);
    const auto cs = calcOrderScore(p, ses.result());
    CHECK(cs.income == doctest::Approx(0.0));
    CHECK(cs.stars == 1);
    // 超时很多也不会让单笔收入变负
    CHECK(calcOrderScore(p, makeResult(0.45, 300.0, 100.0, false)).income == doctest::Approx(0.0));
}

// ---- 星级 ----

TEST_CASE("T027 计分：星级边界 90/70/50/30% 与超时扣 1 星最低 1 星") {
    const auto p = defP();
    CHECK(calcOrderScore(p, makeResult(0.90, 50.0, 100.0)).stars == 5);
    CHECK(calcOrderScore(p, makeResult(0.899, 50.0, 100.0)).stars == 4);
    CHECK(calcOrderScore(p, makeResult(0.70, 50.0, 100.0)).stars == 4);
    CHECK(calcOrderScore(p, makeResult(0.699, 50.0, 100.0)).stars == 3);
    CHECK(calcOrderScore(p, makeResult(0.50, 50.0, 100.0)).stars == 3);
    CHECK(calcOrderScore(p, makeResult(0.499, 50.0, 100.0)).stars == 2);
    CHECK(calcOrderScore(p, makeResult(0.30, 50.0, 100.0)).stars == 2);
    CHECK(calcOrderScore(p, makeResult(0.299, 50.0, 100.0)).stars == 1);
    // 超时扣 1 星，最低 1 星
    CHECK(calcOrderScore(p, makeResult(0.90, 150.0, 100.0)).stars == 4);
    CHECK(calcOrderScore(p, makeResult(0.30, 150.0, 100.0)).stars == 1);
    CHECK(calcOrderScore(p, makeResult(0.20, 150.0, 100.0)).stars == 1);
}

// ---- 称号与罚款 ----

TEST_CASE("T027 称号：四种称号手算验证与罚款扣总收入可为负") {
    const auto p = defP();

    // 1. 金牌骑手：平均星级 ≥ 4.5（5+5+4 = 14/3 ≈ 4.67）
    {
        Run r; r.start();
        OrderRecord o1; o1.done = true; o1.result = makeResult(0.95, 50, 100); r.record(o1); r.advance();
        OrderRecord o2; o2.done = true; o2.result = makeResult(0.95, 50, 100); r.record(o2); r.advance();
        OrderRecord o3; o3.done = true; o3.result = makeResult(0.75, 50, 100); r.record(o3);
        const auto rs = calcRunScore(p, r);
        CHECK(rs.title == 0);
        CHECK(std::string(titleName(rs.title)) == "金牌骑手");
        CHECK(rs.avgStars == doctest::Approx(14.0 / 3.0));
    }

    // 2. 端水大师：平均完好度 ≥ 80% 且至少 2 单超时（平均星级 (4+4+5)/3 = 4.33 < 4.5）
    {
        Run r; r.start();
        OrderRecord o1; o1.done = true; o1.result = makeResult(0.95, 150, 100); r.record(o1); r.advance();
        OrderRecord o2; o2.done = true; o2.result = makeResult(0.90, 150, 100); r.record(o2); r.advance();
        OrderRecord o3; o3.done = true; o3.result = makeResult(0.90, 50, 100);  r.record(o3);
        const auto rs = calcRunScore(p, r);
        CHECK(rs.title == 1);
        CHECK(std::string(titleName(rs.title)) == "端水大师");
    }

    // 3. 人形洒水车：3 单都没超时且平均完好度 < 40%
    {
        Run r; r.start();
        for (int i = 1; i <= 3; ++i) {
            OrderRecord o; o.done = true; o.result = makeResult(0.25, 50, 100);
            r.record(o); if (i < 3) r.advance();
        }
        const auto rs = calcRunScore(p, r);
        CHECK(rs.title == 2);
        CHECK(std::string(titleName(rs.title)) == "人形洒水车");
    }

    // 4. 普通骑手 + 罚款扣总收入可为负
    {
        Run r; r.start();
        for (int i = 1; i <= 3; ++i) {
            OrderRecord o; o.done = true; o.fines = 4; o.result = makeResult(0.70, 150, 100);  // 每单 10 - 5 = 5 元
            r.record(o); if (i < 3) r.advance();
        }
        const auto rs = calcRunScore(p, r);
        CHECK(rs.title == 3);
        CHECK(std::string(titleName(rs.title)) == "普通骑手");
        // 三单收入 15 - 12×5 罚款 = -45 元
        CHECK(rs.totalIncome == doctest::Approx(15.0 - 12.0 * p.fineYuan));
        CHECK(rs.totalIncome < 0.0);
    }
}

// ---- 评语 ----

TEST_CASE("T027 评语：档位优先级（取消 > 拒收 > 泡汤 > 超时 > 洒一半 > 有点洒 > 完好）") {
    const auto p = defP();
    CHECK(reviewTier(p, makeResult(0.10, 200, 100, true),  true)  == ReviewTier::Cancel);
    CHECK(reviewTier(p, makeResult(0.20, 150, 100, false), true)  == ReviewTier::Reject);
    CHECK(reviewTier(p, makeResult(0.55, 150, 100, false), true)  == ReviewTier::Soak);
    CHECK(reviewTier(p, makeResult(0.95, 150, 100, false), false) == ReviewTier::Late);
    CHECK(reviewTier(p, makeResult(0.50, 80,  100, false), false) == ReviewTier::SpillHalf);
    CHECK(reviewTier(p, makeResult(0.75, 80,  100, false), false) == ReviewTier::Spill);
    CHECK(reviewTier(p, makeResult(0.95, 80,  100, false), false) == ReviewTier::Good);
}

TEST_CASE("T027 评语：同种子同结果、固体/液体分组、占位词替换与缺档/坏 JSON 兜底") {
    // 坏 JSON 不崩溃，产出告警并全部档位有默认兜底
    std::vector<std::string> warns;
    const ReviewTable bad = parseReviewsJson("{not valid json!!!", &warns);
    CHECK_FALSE(warns.empty());
    for (int i = 0; i < static_cast<int>(ReviewTier::kCount); ++i) {
        CHECK_FALSE(bad.tiers[static_cast<size_t>(i)].empty());
    }

    // 缺档位 JSON：缺失的档位退回默认句子并产出告警
    warns.clear();
    const ReviewTable partial = parseReviewsJson(R"({"good":["非常棒"],"cancel":["取消了"]})", &warns);
    CHECK(partial.tiers[static_cast<size_t>(ReviewTier::Good)].size() == 1);
    CHECK(partial.tiers[static_cast<size_t>(ReviewTier::Good)][0] == "非常棒");
    CHECK_FALSE(partial.tiers[static_cast<size_t>(ReviewTier::Reject)].empty());
    CHECK(warns.size() >= 4);

    // 同种子同结果 + 固体/液体分组
    const ReviewTable real = loadReviews();
    CHECK(real.tiers[static_cast<size_t>(ReviewTier::Good)].size() >= 5);
    CHECK(real.spillHalfLiquid.size() >= 5);
    CHECK(real.spillHalfSolid.size() >= 5);
    CHECK(real.spillLiquid.size() >= 5);
    CHECK(real.spillSolid.size() >= 5);

    int i1 = -1, i2 = -1;
    const int items1 = box::kFoodFries | box::kFoodCola;
    const auto r1 = pickReview(real, ReviewTier::SpillHalf, items1, 5, 1, 0, &i1, /*solidWorse=*/true);
    const auto r2 = pickReview(real, ReviewTier::SpillHalf, items1, 5, 1, 0, &i2, /*solidWorse=*/true);
    CHECK(r1 == r2);
    CHECK(i1 == i2);
    CHECK(r1.find("{固体}") == std::string::npos);
    CHECK(r1.find("{液体}") == std::string::npos);

    // 替换测试：可乐配「杯」，酸辣粉配「碗」
    CHECK(substituteFood("一{液量}{液体}", box::kFoodCola) == "一杯可乐");
    CHECK(substituteFood("一{液量}{液体}", box::kFoodTub)  == "一碗酸辣粉");
    CHECK(substituteFood("{固体}泡在{液体}里", box::kFoodDumpling | box::kFoodSoup) == "煎饺泡在汤里");
}

// ---- 布局插值 ----

TEST_CASE("T027 布局插值：端点等于 Split / Settle，中间不越出窗口") {
    const ui::LayoutParams params;
    const int W = 1280, H = 720;
    const auto L0 = ui::computeLayout(W, H, ui::LayoutMode::Split, params);
    const auto L0s = ui::computeSettleLayout(0.0f, W, H, params);
    CHECK(L0s.box.x == L0.box.x); CHECK(L0s.box.y == L0.box.y);
    CHECK(L0s.box.w == L0.box.w); CHECK(L0s.box.h == L0.box.h);

    const auto L1 = ui::computeSettleLayout(1.0f, W, H, params);
    // D107：开箱时右上格继续容纳横屏 OneMile 手机。
    CHECK(L1.box.w == 589);
    CHECK(L1.phone.h == 331);
    CHECK(L1.ride.w + params.gap == L1.box.x);
    CHECK(L1.box.h + params.gap == L1.phone.y);

    for (float t : {0.1f, 0.25f, 0.5f, 0.75f, 0.9f}) {
        const auto Lm = ui::computeSettleLayout(t, W, H, params);
        CHECK(Lm.box.x >= 0); CHECK(Lm.box.y >= 0);
        CHECK(Lm.box.x + Lm.box.w <= W); CHECK(Lm.box.y + Lm.box.h <= H);
    }
}

// ---- 下车开箱关键帧 ----

TEST_CASE("T027 下车开箱关键帧：起点在车座、终点站车尾掀盖，全程脚不穿地") {
    const RiderRig rig;
    std::vector<glm::vec3> euler;
    glm::vec3 offset(0.0f);
    float lid = -1.0f;

    // t = 0：坐在车座上，箱盖关闭
    rig.poseSettle(0.0f, euler, offset, lid);
    CHECK(glm::length(offset) < 1e-5f);
    CHECK(lid == doctest::Approx(0.0f));
    const glm::vec3 a0L = rig.settleAnkle(euler, offset, -1);
    const glm::vec3 a0R = rig.settleAnkle(euler, offset, +1);
    CHECK(a0L.y > 0.4f);  // 脚在踏板上
    CHECK(a0R.y > 0.4f);

    // t = 1：站在车身左侧车尾外卖箱旁，箱盖完全掀开，双脚平踩地面
    rig.poseSettle(1.0f, euler, offset, lid);
    CHECK(offset.x < -0.45f);
    CHECK(offset.z > 0.40f);
    CHECK(lid == doctest::Approx(1.0f));
    const glm::vec3 a1L = rig.settleAnkle(euler, offset, -1);
    const glm::vec3 a1R = rig.settleAnkle(euler, offset, +1);
    // 鞋底在脚踝下方 0.065 m；站直时鞋底应紧贴地面 y = 0（允许 ±1.5 cm 误差）
    CHECK(a1L.y - 0.065f == doctest::Approx(0.0f).epsilon(0.015));
    CHECK(a1R.y - 0.065f == doctest::Approx(0.0f).epsilon(0.015));

    // 全程扫描 [0, 1]：脚底绝不穿透地面（y >= -0.02 m），箱盖单调开启
    float prevLid = 0.0f;
    for (int i = 0; i <= 100; ++i) {
        const float p = static_cast<float>(i) * 0.01f;
        rig.poseSettle(p, euler, offset, lid);
        const float shoeL = rig.settleAnkle(euler, offset, -1).y - 0.065f;
        const float shoeR = rig.settleAnkle(euler, offset, +1).y - 0.065f;
        CHECK(shoeL >= -0.02f);
        CHECK(shoeR >= -0.02f);
        CHECK(lid >= prevLid - 1e-5f);
        prevLid = lid;
    }
}
