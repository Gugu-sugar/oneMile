#include "core/fixed_step.h"

namespace core {

int FixedStepClock::advance(double realDt) {
    if (realDt < 0.0) realDt = 0.0;
    m_acc += realDt;
    int steps = 0;
    while (m_acc >= m_dt && steps < m_maxSteps) {
        m_acc -= m_dt;
        ++steps;
    }
    // 补到上限仍有积压：丢掉多余的整步，只保留不足一步的零头，避免死亡螺旋
    if (m_acc >= m_dt) {
        const double keep = m_acc - static_cast<int>(m_acc / m_dt) * m_dt;
        m_dropped += m_acc - keep;
        m_acc = keep;
    }
    return steps;
}

}  // namespace core
