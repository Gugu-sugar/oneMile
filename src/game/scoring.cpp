#include "game/scoring.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "core/paths.h"
#include "core/rng.h"
#include "core/tuning.h"

namespace game {
namespace {

struct FoodInfo {
    int bit;
    bool liquid;
    const char* name;
    const char* unit;  // 液体量词（碗 / 杯）
};

constexpr FoodInfo kFoodInfos[] = {
    {1 << 0, false, "薯条",   "盒"},
    {1 << 1, true,  "汤",     "碗"},
    {1 << 2, true,  "可乐",   "杯"},
    {1 << 3, false, "煎饺",   "盘"},
    {1 << 4, true,  "酸辣粉", "碗"},
};

void replaceAll(std::string& s, const char* from, const char* to) {
    const size_t flen = std::strlen(from);
    const size_t tlen = std::strlen(to);
    for (size_t pos = s.find(from); pos != std::string::npos; pos = s.find(from, pos)) {
        s.replace(pos, flen, to, tlen);
        pos += tlen;
    }
}

ReviewTable defaultReviews() {
    static const char* kDefaults[] = {
        "订单已取消，这让我等了好久。",
        "餐品损毁严重，已拒收。",
        "{固体}泡在{液体}里，这算新菜吗？",
        "{液体}还在，但已经和我的心一样凉了。",
        "我点的是一{液量}{液体}，收到的是半{液量}{液体}和一个{液体}味的箱子。",
        "{液体}少了一点，不影响吃，勉强接受。",
        "{液体}一滴没洒，骑手是端着走过来的吧。",
    };
    ReviewTable t;
    for (int i = 0; i < static_cast<int>(ReviewTier::kCount); ++i) {
        t.tiers[static_cast<size_t>(i)] = {kDefaults[i]};
    }
    t.spillHalfLiquid = {kDefaults[static_cast<int>(ReviewTier::SpillHalf)]};
    t.spillHalfSolid  = {"{固体}洒了一半在箱底，另一半勉强能吃。"};
    t.spillLiquid     = {kDefaults[static_cast<int>(ReviewTier::Spill)]};
    t.spillSolid      = {"{固体}掉了几块，整体还行。"};
    return t;
}

bool readStrArray(const nlohmann::json& obj, const char* key, std::vector<std::string>& dst) {
    const auto it = obj.find(key);
    if (it == obj.end() || !it->is_array()) return false;
    std::vector<std::string> out;
    for (const auto& elem : *it) {
        if (elem.is_string()) {
            const std::string s = elem.get<std::string>();
            if (!s.empty()) out.push_back(s);
        }
    }
    if (out.empty()) return false;
    dst = std::move(out);
    return true;
}

}  // namespace

// ---- ScoreParams ----

ScoreParams readScoreParams() {
    auto& t = core::Tuning::instance();
    ScoreParams p;
    t.def("score.base_fee",           p.baseFee,          0.0, 100.0, "基础配送费（元）");
    t.def("score.bonus_thresh",       p.bonusThresh,      0.0, 1.0,   "完好度 ≥ 此值加小费（design：0.90）");
    t.def("score.bonus_yuan",         p.bonusYuan,        0.0, 20.0,  "完好度小费（元）");
    t.def("score.deduct_thresh",      p.deductThresh,     0.0, 1.0,   "完好度 ≥ 此值不扣钱（design：0.60）");
    t.def("score.deduct_mid",         p.deductMid,        0.0, 1.0,   "完好度 ≥ 此值扣钱，< 此值拒收（design：0.30）");
    t.def("score.deduct_yuan",        p.deductYuan,       0.0, 20.0,  "完好度扣款（元）");
    t.def("score.early_step_s",       p.earlyStep,        1.0, 60.0,  "每提前这么多秒加一档小费 s（design：10）");
    t.def("score.early_yuan",         p.earlyYuan,        0.0, 5.0,   "每档准时小费（元）");
    t.def("score.early_max",          p.earlyMax,         0.0, 20.0,  "准时小费上限（元）");
    t.def("score.late_step_s",        p.lateStep,         1.0, 60.0,  "每超时这么多秒扣一档 s（design：10）");
    t.def("score.late_yuan",          p.lateYuan,         0.0, 5.0,   "每档超时扣款（元）");
    t.def("score.star5",              p.starThresh5,      0.0, 1.0,   "完好度 ≥ 此值给 5 星（design：0.90）");
    t.def("score.star4",              p.starThresh4,      0.0, 1.0,   "完好度 ≥ 此值给 4 星（design：0.70）");
    t.def("score.star3",              p.starThresh3,      0.0, 1.0,   "完好度 ≥ 此值给 3 星（design：0.50）");
    t.def("score.star2",              p.starThresh2,      0.0, 1.0,   "完好度 ≥ 此值给 2 星（design：0.30）");
    t.def("score.title_gold_stars",   p.titleGoldStars,   1.0, 5.0,   "金牌骑手：平均星级 ≥ 此值");
    t.def("score.title_master_integ", p.titleMasterInteg, 0.0, 1.0,   "端水大师：平均完好度 ≥ 此值");
    t.def("score.title_master_late",  static_cast<double>(p.titleMasterLate),
          0.0, 3.0, "端水大师：至少这么多单超时");
    t.def("score.title_water_integ",  p.titleWaterInteg,  0.0, 1.0,   "人形洒水车：平均完好度 < 此值");

    p.baseFee          = t.f("score.base_fee");
    p.bonusThresh      = t.f("score.bonus_thresh");
    p.bonusYuan        = t.f("score.bonus_yuan");
    p.deductThresh     = t.f("score.deduct_thresh");
    p.deductMid        = t.f("score.deduct_mid");
    p.deductYuan       = t.f("score.deduct_yuan");
    p.earlyStep        = t.f("score.early_step_s");
    p.earlyYuan        = t.f("score.early_yuan");
    p.earlyMax         = t.f("score.early_max");
    p.lateStep         = t.f("score.late_step_s");
    p.lateYuan         = t.f("score.late_yuan");
    p.starThresh5      = t.f("score.star5");
    p.starThresh4      = t.f("score.star4");
    p.starThresh3      = t.f("score.star3");
    p.starThresh2      = t.f("score.star2");
    p.titleGoldStars   = t.f("score.title_gold_stars");
    p.titleMasterInteg = t.f("score.title_master_integ");
    p.titleMasterLate  = static_cast<int>(std::lround(t.f("score.title_master_late")));
    p.titleWaterInteg  = t.f("score.title_water_integ");
    if (t.entries().count("police.fine_yuan")) p.fineYuan = t.f("police.fine_yuan");
    return p;
}

// ---- 一单计分 ----

OrderScore calcOrderScore(const ScoreParams& p, const SessionResult& res, int /*fines*/) {
    OrderScore s;
    // 取消 / 拒收：本单收入 = 0，1 星
    if (res.canceled || res.integrity < p.deductMid) {
        s.income = 0.0;
        s.stars = 1;
        s.rejected = (!res.canceled && res.integrity < p.deductMid);
        return s;
    }

    // 基础费 + 完好度奖惩
    s.income = p.baseFee;
    if (res.integrity >= p.bonusThresh) {
        s.integrityDelta = p.bonusYuan;
    } else if (res.integrity < p.deductThresh) {
        s.integrityDelta = -p.deductYuan;
    }
    s.income += s.integrityDelta;

    // 时间奖惩（每 10 s 一档，向下取整）
    const double delta = res.limitS - res.timeS;
    if (delta > 0.0) {
        const int steps = static_cast<int>(std::floor((delta + 1e-9) / p.earlyStep));
        s.timeDelta = std::min(p.earlyYuan * steps, p.earlyMax);
    } else if (delta < 0.0) {
        const int steps = static_cast<int>(std::floor((-delta + 1e-9) / p.lateStep));
        s.timeDelta = -p.lateYuan * steps;
    }
    s.income += s.timeDelta;
    s.income = std::max(0.0, s.income);  // 本单收入最低为 0

    // 星级
    if (res.integrity >= p.starThresh5) s.stars = 5;
    else if (res.integrity >= p.starThresh4) s.stars = 4;
    else if (res.integrity >= p.starThresh3) s.stars = 3;
    else if (res.integrity >= p.starThresh2) s.stars = 2;
    else s.stars = 1;
    if (res.late()) s.stars = std::max(1, s.stars - 1);
    return s;
}

// ---- 一局计分 ----

RunScore calcRunScore(const ScoreParams& p, const Run& run) {
    RunScore rs;
    int totalFines = 0;
    double sumStars = 0.0, sumInteg = 0.0;
    for (int i = 1; i <= Run::kOrders; ++i) {
        const OrderRecord& rec = run.recordOf(i);
        if (!rec.done) continue;
        const OrderScore os = calcOrderScore(p, rec.result, rec.fines);
        rs.orders[static_cast<size_t>(i - 1)] = os;
        rs.totalIncome += os.income;
        sumStars += os.stars;
        sumInteg += rec.result.integrity;
        totalFines += rec.fines;
        ++rs.doneCount;
        if (rec.result.late() || rec.result.canceled) ++rs.lateCount;
    }
    rs.totalFines = totalFines;
    rs.totalIncome -= p.fineYuan * totalFines;  // 罚款从总收入扣，可以为负
    if (rs.doneCount > 0) {
        rs.avgStars = sumStars / rs.doneCount;
        rs.avgInteg = sumInteg / rs.doneCount;
    }

    // 称号：按优先级取第一个命中的（D095 默认假设 5）
    if (rs.avgStars >= p.titleGoldStars) {
        rs.title = 0;  // 金牌骑手
    } else if (rs.avgInteg >= p.titleMasterInteg && rs.lateCount >= p.titleMasterLate) {
        rs.title = 1;  // 端水大师
    } else if (rs.lateCount == 0 && rs.avgInteg < p.titleWaterInteg) {
        rs.title = 2;  // 人形洒水车
    } else {
        rs.title = 3;  // 普通骑手
    }
    return rs;
}

const char* titleName(int t) {
    static const char* kNames[] = {"金牌骑手", "端水大师", "人形洒水车", "普通骑手"};
    if (t < 0 || t > 3) return "普通骑手";
    return kNames[t];
}

// ---- 评语 ----

ReviewTier reviewTier(const ScoreParams& p, const SessionResult& res, bool soaked) {
    if (res.canceled) return ReviewTier::Cancel;
    if (res.integrity < p.deductMid) return ReviewTier::Reject;
    if (soaked) return ReviewTier::Soak;
    if (res.late()) return ReviewTier::Late;
    if (res.integrity < p.deductThresh) return ReviewTier::SpillHalf;
    if (res.integrity < p.bonusThresh) return ReviewTier::Spill;
    return ReviewTier::Good;
}

const char* tierName(ReviewTier t) {
    static const char* kNames[] = {
        "cancel", "reject", "soak", "late", "spill_half", "spill", "good"
    };
    const int i = static_cast<int>(t);
    if (i < 0 || i >= static_cast<int>(ReviewTier::kCount)) return "good";
    return kNames[i];
}

ReviewTable parseReviewsJson(const std::string& src, std::vector<std::string>* warnings) {
    ReviewTable table = defaultReviews();
    auto warn = [&](const std::string& msg) {
        if (warnings) warnings->push_back(msg);
    };

    const nlohmann::json j = nlohmann::json::parse(src, nullptr, /*allow_exceptions=*/false);
    if (j.is_discarded() || !j.is_object()) {
        warn("reviews.json 格式错误，使用默认评语");
        return table;
    }

    for (int i = 0; i < static_cast<int>(ReviewTier::kCount); ++i) {
        const auto tier = static_cast<ReviewTier>(i);
        const char* key = tierName(tier);
        if (tier == ReviewTier::SpillHalf) {
            const bool hasL = readStrArray(j, "spill_half_liquid", table.spillHalfLiquid);
            const bool hasS = readStrArray(j, "spill_half_solid", table.spillHalfSolid);
            const bool hasG = readStrArray(j, key, table.tiers[static_cast<size_t>(i)]);
            if (!hasG && hasL) table.tiers[static_cast<size_t>(i)] = table.spillHalfLiquid;
            if (!hasL && hasG) table.spillHalfLiquid = table.tiers[static_cast<size_t>(i)];
            if (!hasS && hasG) table.spillHalfSolid  = table.tiers[static_cast<size_t>(i)];
            if (!hasL && !hasS && !hasG) warn("reviews.json 缺少档位「spill_half」，使用默认句子");
        } else if (tier == ReviewTier::Spill) {
            const bool hasL = readStrArray(j, "spill_liquid", table.spillLiquid);
            const bool hasS = readStrArray(j, "spill_solid", table.spillSolid);
            const bool hasG = readStrArray(j, key, table.tiers[static_cast<size_t>(i)]);
            if (!hasG && hasL) table.tiers[static_cast<size_t>(i)] = table.spillLiquid;
            if (!hasL && hasG) table.spillLiquid = table.tiers[static_cast<size_t>(i)];
            if (!hasS && hasG) table.spillSolid  = table.tiers[static_cast<size_t>(i)];
            if (!hasL && !hasS && !hasG) warn("reviews.json 缺少档位「spill」，使用默认句子");
        } else {
            if (!readStrArray(j, key, table.tiers[static_cast<size_t>(i)])) {
                warn(std::string("reviews.json 缺少档位「") + key + "」，使用默认句子");
            }
        }
    }
    return table;
}

ReviewTable loadReviews() {
    const std::string path = core::projectPath("config/reviews.json");
    std::ifstream f(path);
    if (!f.is_open()) {
        std::fprintf(stderr, "[WARN] 找不到 %s，使用默认评语\n", path.c_str());
        return defaultReviews();
    }
    const std::string src((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<std::string> warnings;
    ReviewTable table = parseReviewsJson(src, &warnings);
    for (const std::string& w : warnings) {
        std::fprintf(stderr, "[WARN] %s\n", w.c_str());
    }
    return table;
}

std::string substituteFood(const std::string& tpl, int items) {
    const char* solidName = nullptr;
    const char* liquidName = nullptr;
    const char* liquidUnit = "碗";
    const char* anyName = nullptr;
    for (const auto& info : kFoodInfos) {
        if (!(items & info.bit)) continue;
        if (!anyName) anyName = info.name;
        if (!info.liquid && !solidName) solidName = info.name;
        if (info.liquid && !liquidName) {
            liquidName = info.name;
            liquidUnit = info.unit;
        }
    }
    if (!anyName) anyName = "餐品";
    if (!solidName) solidName = anyName;
    if (!liquidName) liquidName = anyName;

    std::string result = tpl;
    replaceAll(result, "{固体}", solidName);
    replaceAll(result, "{液体}", liquidName);
    replaceAll(result, "{餐品}", anyName);
    replaceAll(result, "{液量}", liquidUnit);
    return result;
}

std::string pickReview(const ReviewTable& table, ReviewTier tier, int items,
                       std::uint64_t seed, int order, int restarts, int* idxOut,
                       bool solidWorse) {
    bool hasSolid = false, hasLiquid = false;
    for (const auto& info : kFoodInfos) {
        if (!(items & info.bit)) continue;
        if (info.liquid) hasLiquid = true;
        else hasSolid = true;
    }

    // 「洒了一半」和「有点洒」按固体 / 液体分组（D095）
    const std::vector<std::string>* pool = &table.tiers[static_cast<size_t>(tier)];
    const bool useSolid = (hasSolid && !hasLiquid) || (hasSolid && hasLiquid && solidWorse);
    if (tier == ReviewTier::SpillHalf) {
        const auto& sub = useSolid ? table.spillHalfSolid : table.spillHalfLiquid;
        if (!sub.empty()) pool = &sub;
    } else if (tier == ReviewTier::Spill) {
        const auto& sub = useSolid ? table.spillSolid : table.spillLiquid;
        if (!sub.empty()) pool = &sub;
    }

    // 若本单只有液体（如第 3 单酸辣粉）或只有固体，优先避开依赖缺失类型的模板
    std::vector<size_t> valid;
    valid.reserve(pool->size());
    for (size_t i = 0; i < pool->size(); ++i) {
        const std::string& s = (*pool)[i];
        if (!hasSolid && s.find("{固体}") != std::string::npos) continue;
        if (!hasLiquid && s.find("{液体}") != std::string::npos) continue;
        valid.push_back(i);
    }

    // 独立随机子流：seed + order + restarts，不影响场景主 PRNG
    core::Pcg32 rng;
    rng.reseed(seed ^ (static_cast<std::uint64_t>(0x7027) << 32),
               static_cast<std::uint64_t>(order) * 100 + static_cast<std::uint64_t>(restarts));

    size_t idx = 0;
    if (!valid.empty()) {
        idx = valid[rng.next() % valid.size()];
    } else if (!pool->empty()) {
        idx = rng.next() % pool->size();
    }
    if (idxOut) *idxOut = static_cast<int>(idx);
    if (pool->empty()) return "谢谢惠顾。";
    return substituteFood((*pool)[idx], items);
}

int reviewCode(ReviewTier tier, int idx) {
    return static_cast<int>(tier) * 100 + idx;
}

}  // namespace game
