#include "game/playtest_rounds.h"

#include <cmath>

namespace game {

void RoundTracker::step(const RoundRules& rules, const RoundSample& sample, double dt) {
    if (m_current.finished) return;  // 成绩已锁定：完成后继续骑不影响本局结果

    const double speed = std::abs(sample.speed);
    if (!m_started && speed <= rules.stopSpeed) return;  // 还没出发：看说明的时间不计入用时
    m_started = true;

    m_current.time += dt;
    m_current.distance += speed * dt;
    m_current.soup = sample.soup;
    m_current.fries = sample.fries;

    if (m_current.distance >= rules.targetDistance && speed <= rules.stopSpeed) {
        m_current.finished = true;
        m_current.onTime = m_current.time <= rules.targetTime;
    }
}

void RoundTracker::restart() {
    const bool counted = m_current.finished || m_current.distance >= kMinCountedDistance;
    const int nextIndex = counted ? m_current.index + 1 : m_current.index;
    if (counted) m_history.push_back(m_current);
    m_current = RoundResult{};
    m_current.index = nextIndex;
    m_started = false;
}

}  // namespace game
