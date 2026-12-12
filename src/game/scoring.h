#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "game/run.h"

namespace game {

// T027 计分：输入一单或一局的成绩，按 design「结算与评分」计算收入、星级、称号和评语。
// 纯函数，可单元测试。所有门槛和金额通过 readScoreParams() 从 tuning 读取。

struct ScoreParams {
    // ---- 收入 ----
    double baseFee = 10.0;         // score.base_fee：基础配送费（元）
    double bonusThresh = 0.90;     // score.bonus_thresh：加小费的完好度门槛
    double bonusYuan = 3.0;        // score.bonus_yuan：完好度 ≥ 门槛时加
    double deductThresh = 0.60;    // score.deduct_thresh：扣钱的完好度门槛（≥ 60% 不动）
    double deductMid = 0.30;       // score.deduct_mid：30–60% 扣
    double deductYuan = 5.0;       // score.deduct_yuan：扣的金额
    // 顾客拒收：< deductMid，本单收入 = 0
    double earlyStep = 10.0;       // score.early_step_s：每提前这么多秒加小费
    double earlyYuan = 0.5;        // score.early_yuan：每档加（最多 earlyMax）
    double earlyMax = 3.0;         // score.early_max
    double lateStep = 10.0;        // score.late_step_s：每超时这么多秒扣
    double lateYuan = 1.0;         // score.late_yuan：每档扣
    double fineYuan = 5.0;         // police.fine_yuan：每次罚款（从总收入扣）
    // ---- 星级 ----
    double starThresh5 = 0.90;     // score.star5
    double starThresh4 = 0.70;     // score.star4
    double starThresh3 = 0.50;     // score.star3
    double starThresh2 = 0.30;     // score.star2
    // 超时再扣 1 星，最低 1 星
    // ---- 称号门槛（D095 默认假设 5）----
    double titleGoldStars = 4.5;       // score.title_gold_stars：金牌骑手：平均星级 ≥ 此值
    double titleMasterInteg = 0.80;    // score.title_master_integ：端水大师：平均完好度 ≥ 此值
    int    titleMasterLate = 2;        // score.title_master_late：且至少这么多单超时
    double titleWaterInteg = 0.40;     // score.title_water_integ：人形洒水车：平均完好度 < 此值（且 3 单都没超时）
};

// 登记全部 score.* tuning 参数并读取当前值（在 DeliveryScene 构造函数中调用一次即可写入 tuning.json）
ScoreParams readScoreParams();

// ---- 一单的结算 ----

struct OrderScore {
    double income = 0.0;        // 本单收入（元，≥ 0；拒收/取消为 0）
    double integrityDelta = 0.0;// 完好度奖惩（+3 / 0 / -5）
    double timeDelta = 0.0;     // 时间奖惩（+0.5×档 封顶 +3 / -1×档）
    int stars = 1;              // 本单星级（1..5）
    bool rejected = false;      // 顾客拒收（非取消且完好度 < 30%）
};

// fines 只在显示用，本单 income 不扣罚款；罚款统一在 calcRunScore / 累计总收入里扣除
OrderScore calcOrderScore(const ScoreParams& p, const SessionResult& res, int fines = 0);

// ---- 一局结算 ----

struct RunScore {
    std::array<OrderScore, 3> orders{};
    double totalIncome = 0.0;   // 已完成单子收入之和 − 总罚款（允许为负）
    double avgStars = 0.0;      // 已完成单子平均星级（1..5）
    double avgInteg = 0.0;      // 已完成单子平均完好度（0..1）
    int doneCount = 0;          // 已完成单数（0..3）
    int lateCount = 0;          // 超时单数（含取消）
    int totalFines = 0;         // 总罚款次数
    int title = 3;              // 称号编号：0 金牌骑手 / 1 端水大师 / 2 人形洒水车 / 3 普通骑手
};

RunScore calcRunScore(const ScoreParams& p, const Run& run);

// 称号编号对应的中文字符串
const char* titleName(int t);

// ---- 顾客评语 ----

// 评语档位（按优先级取第一个命中的）
enum class ReviewTier { Cancel = 0, Reject, Soak, Late, SpillHalf, Spill, Good, kCount };

ReviewTier reviewTier(const ScoreParams& p, const SessionResult& res, bool soaked);
const char* tierName(ReviewTier t);  // JSON 里的档位 key

// 评语表：「洒了一半」和「有点洒」按固体（薯条、煎饺）/ 液体（汤、可乐、酸辣粉）各有一组（D095）
struct ReviewTable {
    std::array<std::vector<std::string>, static_cast<int>(ReviewTier::kCount)> tiers;
    std::vector<std::string> spillHalfSolid;
    std::vector<std::string> spillHalfLiquid;
    std::vector<std::string> spillSolid;
    std::vector<std::string> spillLiquid;
};

// 解析 reviews.json 文本：坏文件或缺少任何档位时回退默认兜底句子，不崩溃；告警写入 warnings（可选）
ReviewTable parseReviewsJson(const std::string& src, std::vector<std::string>* warnings = nullptr);

// 从 config/reviews.json 加载评语表；失败或缺少档位时打印 [WARN] 并用默认句子兜底
ReviewTable loadReviews();

// 把评语里的占位词替换成这一单的实际餐品名（items 是 FoodBits 按位）
// 支持：{固体} / {液体} / {餐品} / {液量}（碗/杯）
std::string substituteFood(const std::string& tpl, int items);

// 用订单随机流的独立子流抽一条评语（种子 + 第几单 + 重来次数 → 回放可复现）
// solidWorse：当同时有固体和液体且落入「洒了一半 / 有点洒」时，是否优先选固体组（D095）
// idxOut（可选）：抽中的条目号（0 起），配合 tier 用 reviewCode 写进 CSV
std::string pickReview(const ReviewTable& table, ReviewTier tier, int items,
                       std::uint64_t seed, int order, int restarts, int* idxOut = nullptr,
                       bool solidWorse = false);

// 评语档位 × 100 + 条目号（CSV score.review 列用）
int reviewCode(ReviewTier tier, int idx);

}  // namespace game
