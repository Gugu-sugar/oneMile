#pragma once

namespace game {

// T013 一单的状态机（纯逻辑，只由物理步驱动，所以回放能复现同样的成绩）。
//
//   Card（接单卡片，cardS 秒，车被按住，计时不走）
//     → Riding（计时；在光圈里、车速低于 stopKmh 连续保持 stopHoldS 秒 → 送达）
//     → Settled（成绩锁定，车被按住，等玩家按 R 重来或 Enter 下一单）
//   T026：Riding 时计时超过「时限 + cancelS」也进 Settled，成绩标「已取消」（design：超时 60 秒订单取消）
//
// 场景负责按键：R → restart()（同一单从头来），Enter（只在 Settled 时）→ 换新路线后 restart()。
struct SessionRules {
    double cardS = 3.0;      // 接单卡片显示多久 s（design：3 秒后自动开始）
    double stopKmh = 1.0;    // 低于它算停住 km/h
    double stopHoldS = 0.5;  // 在光圈里停住要保持多久 s
    double cancelS = 1e30;   // T026：超时这么多秒订单取消、直接结算（design：60；T013 的旧流程不取消）
};

struct SessionSample {
    bool inRing = false;  // 车在光圈里
    double speed = 0;     // 车速 m/s（倒车为负，按绝对值算）
    double soup = 1;      // 汤剩余比例 0..1
    double fries = 1;     // 薯条留在盒内的比例 0..1
    double integrity = -1;  // T026：这一单的完好度（场景按这一单送的东西算好）；< 0 时按 T013 取汤和薯条的平均
};

struct SessionResult {
    double timeS = 0;      // 用时 s（从卡片消失开始算）
    double limitS = 0;     // 时限 s
    double soup = 1, fries = 1;
    double integrity = 1;  // 完好度（T013：汤和薯条的平均；T026：这一单送的几样的平均）
    bool canceled = false;  // T026：超时 cancelS 秒，订单取消
    bool late() const { return timeS > limitS; }
};

class Session {
public:
    enum class Phase { Card = 0, Riding = 1, Settled = 2 };

    // 开始（或重新开始）一单：回到卡片阶段，计时清零
    void restart(double limitS);
    void step(const SessionRules& rules, const SessionSample& s, double dt);

    Phase phase() const { return m_phase; }
    bool holdsVehicle() const { return m_phase != Phase::Riding; }  // 卡片和结算时车不能动
    double cardLeft(const SessionRules& r) const { return m_phase == Phase::Card ? r.cardS - m_cardT : 0.0; }
    double time() const { return m_time; }
    double limit() const { return m_limit; }
    double holdTime() const { return m_hold; }
    const SessionResult& result() const { return m_result; }  // Settled 以后才有意义
    int restarts() const { return m_restarts; }

private:
    Phase m_phase = Phase::Card;
    double m_cardT = 0, m_time = 0, m_hold = 0, m_limit = 0;
    SessionResult m_result;
    int m_restarts = -1;  // 第一次 restart() 是开局，不算重来
};

}  // namespace game
