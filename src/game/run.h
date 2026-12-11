#pragma once
#include <array>

#include "box/food.h"
#include "game/session.h"

namespace game {

// T026 一局三单（纯逻辑，只由场景的物理步驱动，回放能复现）。
//
//   第 1 单 → 第 2 单 → 第 3 单 → 一局结束（Finished）→ Enter 开新一局
//
// 箱子开局塞满三单的东西（D094），每送完一单拿走那一单的；每单的完好度只算这一单送的东西：
// 固体按「留在容器里的比例」、液体按「剩余比例」，一单两样取平均（D095、D096）。

// 箱子里的餐品（按位），定义在 box/food.h（箱子模块也要用）
using box::FoodBits;
using enum box::FoodBits;

// 每单送哪几样（D096）：第 1 单薯条 + 可乐，第 2 单汤 + 煎饺，第 3 单酸辣粉
int orderItems(int order);  // order = 1..3
// 第 order 单开始时箱子里还有哪些：满箱减去前面几单送走的
int itemsLeftAt(int order);

// 各样餐品此刻的完好比例 0..1（没有的那样不看）
struct FoodFractions {
    double fries = 1, soup = 1, cola = 1, dumpling = 1, tub = 1;
};
// 这一单的完好度 = 这一单送的几样取平均
double orderIntegrity(int items, const FoodFractions& f);

// 难度表：按第几单取值（下标 0..2 = 第 1..3 单），tuning run.*_1/_2/_3
struct RunTable {
    std::array<double, 3> limitFactor{1.6, 1.4, 1.25};  // 时限系数（design）
    std::array<double, 3> clutterScale{0.5, 1.0, 1.0};  // 杂物密度倍数（乘在 clutter.minor_groups / major_groups 上）
    std::array<double, 3> swarmScale{0.0, 1.0, 1.5};    // 骑手群概率倍数（乘在 swarm.prob 上）
    std::array<double, 3> swarmCooldown{20.0, 20.0, 12.0};  // 骑手群冷却 s
    std::array<int, 3> swarmExtra{0, 0, 2};             // 每群多几个人
    std::array<int, 3> police{0, 0, 2};                 // 交警路口数
};

// 一单记下来的成绩
struct OrderRecord {
    bool done = false;   // 这一单结算过
    SessionResult result;  // 用时、时限、完好度、是否取消
    int fines = 0;       // 交警罚款次数
    int items = 0;       // 这一单送的是哪几样
    FoodFractions food;  // 结算那一刻各样餐品的比例
};

class Run {
public:
    static constexpr int kOrders = 3;
    enum class Phase { Ordering = 0, Finished = 1 };

    void start();  // 新一局：回到第 1 单，成绩清空
    // 这一单结算（Session 进入 Settled 的那一步调用）。第 3 单结算后一局结束
    void record(const OrderRecord& r);
    // R：重来当前这一单。这一单的成绩清掉；一局已经结束时回到「第 3 单进行中」
    void restartOrder();
    // Enter：当前这一单结算过、还没到第 3 单 → 进下一单，返回 true
    bool advance();

    int order() const { return m_order; }  // 1..3
    Phase phase() const { return m_phase; }
    bool finished() const { return m_phase == Phase::Finished; }
    const OrderRecord& recordOf(int order) const { return m_records[static_cast<size_t>(order - 1)]; }
    int runs() const { return m_runs; }  // 开过几局（含当前）

private:
    int m_order = 1;
    Phase m_phase = Phase::Ordering;
    std::array<OrderRecord, kOrders> m_records{};
    int m_runs = 0;
};

}  // namespace game
