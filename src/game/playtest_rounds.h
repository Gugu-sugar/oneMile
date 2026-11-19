#pragma once
#include <vector>

namespace game {

// 试玩一局的规则（tuning：playtest.*）
struct RoundRules {
    double targetDistance = 300.0;  // 骑满多少米算到达 m
    double targetTime = 40.0;       // 目标用时 s，超过只标记「超时」，不扣分
    double stopSpeed = 1.0 / 3.6;   // 车速低于它算停稳 m/s；高于它才开始计时
};

// 每个物理步喂给计分器的车和餐品状态
struct RoundSample {
    double speed = 0.0;  // 车速 m/s（倒车为负，按绝对值算）
    double soup = 1.0;   // 汤剩余比例 0..1
    double fries = 1.0;  // 薯条留在盒内的比例 0..1
};

struct RoundResult {
    int index = 1;          // 第几局，从 1 开始
    double time = 0.0;      // 用时 s：从车动起来开始算
    double distance = 0.0;  // 里程 m
    double soup = 1.0;
    double fries = 1.0;
    bool finished = false;  // 骑满目标里程并停稳
    bool onTime = false;    // 完成且没有超过目标用时
};

// 一局的计分器。纯逻辑，只由物理步驱动，所以回放能复现同样的成绩。
//
// 一局的流程：车动起来开始计时 → 骑满目标里程后停稳，成绩锁定 → 按 R 归档并开始下一局。
// 没完成就按 R，成绩记为「未完成」。几乎没动就按 R（连按、误触）不算一局。
class RoundTracker {
public:
    // 里程不足这个值就按 R，不算一局 m
    static constexpr double kMinCountedDistance = 1.0;

    void step(const RoundRules& rules, const RoundSample& sample, double dt);
    // 玩家按 R：必须在场景复位之前调用，这样记下的是复位前的成绩
    void restart();

    const RoundResult& current() const { return m_current; }
    bool started() const { return m_started; }
    const std::vector<RoundResult>& history() const { return m_history; }

private:
    RoundResult m_current;
    bool m_started = false;
    std::vector<RoundResult> m_history;
};

}  // namespace game
