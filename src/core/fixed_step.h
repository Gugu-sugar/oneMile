#pragma once

namespace core {

// 物理步长：120 Hz。整个项目的模拟都以这个固定 dt 推进，与渲染帧率无关。
inline constexpr double kPhysicsHz = 120.0;
inline constexpr double kPhysicsDt = 1.0 / kPhysicsHz;
// 单帧最多补几步。卡顿 1 秒时如果一口气补 120 步，补步本身又会更卡，形成「死亡螺旋」；
// 超出的时间直接丢弃（游戏表现为短暂变慢），换取不卡死。
inline constexpr int kMaxStepsPerFrame = 8;
// --fast 模式下每渲染帧推进的步数（不看真实时间）
inline constexpr int kFastStepsPerFrame = 2;

// 累加器式固定步长时钟（"Fix Your Timestep!"，Glenn Fiedler）。
// 每帧把真实经过的时间存进累加器，攒够一个 dt 就走一步物理；
// 剩下不足一步的部分用 alpha = 剩余 / dt 表示，交给渲染做插值。
class FixedStepClock {
public:
    explicit FixedStepClock(double dt = kPhysicsDt, int maxSteps = kMaxStepsPerFrame)
        : m_dt(dt), m_maxSteps(maxSteps) {}

    // 输入本帧经过的真实时间（秒），返回本帧应执行的物理步数
    int advance(double realDt);
    // 渲染插值系数，范围 [0, 1)：0 = 刚好在上一步，接近 1 = 快到下一步
    double alpha() const { return m_acc / m_dt; }
    double dt() const { return m_dt; }
    // 被丢弃的时间总量（秒），用于调试显示
    double droppedTime() const { return m_dropped; }

private:
    double m_dt;
    int m_maxSteps;
    double m_acc = 0.0;
    double m_dropped = 0.0;
};

}  // namespace core
