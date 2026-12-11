#include "game/session.h"

#include <cmath>

namespace game {

void Session::restart(double limitS) {
    m_phase = Phase::Card;
    m_cardT = m_time = m_hold = 0;
    m_limit = limitS;
    m_result = SessionResult{};
    ++m_restarts;
}

void Session::step(const SessionRules& rules, const SessionSample& s, double dt) {
    switch (m_phase) {
        case Phase::Card:
            m_cardT += dt;
            // 卡片的最后一步结束后进入骑行；这一步不计时（卡片期间计时不走）
            if (m_cardT >= rules.cardS - 1e-9) m_phase = Phase::Riding;
            break;
        case Phase::Riding: {
            m_time += dt;
            const bool stopped = std::abs(s.speed) * 3.6 < rules.stopKmh;
            // 「停稳」要连续保持：出了光圈或者又动起来，就从头计
            m_hold = (s.inRing && stopped) ? m_hold + dt : 0.0;
            const bool delivered = m_hold >= rules.stopHoldS - 1e-9;
            // T026：超时满 cancelS 秒订单取消（同一步里刚好停稳的，算送达）
            const bool canceled = !delivered && m_time >= m_limit + rules.cancelS - 1e-9;
            if (delivered || canceled) {
                m_phase = Phase::Settled;
                m_result.timeS = m_time;
                m_result.limitS = m_limit;
                m_result.soup = s.soup;
                m_result.fries = s.fries;
                m_result.integrity = s.integrity >= 0.0 ? s.integrity : 0.5 * (s.soup + s.fries);
                m_result.canceled = canceled;
            }
            break;
        }
        case Phase::Settled: break;  // 成绩锁定
    }
}

}  // namespace game
