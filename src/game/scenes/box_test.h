#pragma once
#include <glm/glm.hpp>

#include "box/box_input.h"
#include "box/box_scene.h"
#include "core/scene.h"

namespace game {

// 键盘直接产生 BoxInput（tech-spec §2：BoxInput 的三个来源之一），用来不骑车也能打磨箱子。
// 不新增按键（Key 枚举不动，旧回放不受影响），复用骑车的键位，含义尽量贴近骑车时的感受：
//   W：向前加速（箱子加速度朝 -z）      S：刹车（加速度朝 +z）
//   A：左转（向心加速度朝左 -x）        D：右转（朝右 +x）
//   空格：颠簸一次（T006 修订）。竖直加速度走一个正弦周期：先被往上顶（东西变重），再下落（接近失重）。
//         按住不放就一个接一个地颠（搓板路）
//   Tab：猛颠一次（T007）。形状和空格一样，但又短又狠，向下的加速度超过 g，薯条才飞得起来。
//         空格的峰值 9 m/s² 小于 g，颠不起薯条；空格的参数不改，免得影响 soup_bump 回放（D025）
// 水平方向的目标加速度经过一阶低通（时间常数 boxtest.tau），不会阶跃；颠簸不过低通。箱子不倾斜（tilt 恒为单位四元数）。
struct BoxTestParams {
    double forward = 3.0;   // 前后加速度 m/s²
    double lateral = 4.0;   // 左右（向心）加速度 m/s²
    double vertical = 9.0;  // 颠簸的竖直加速度峰值 m/s²（9.81 时下落段刚好失重）
    double tau = 0.1;       // 低通时间常数 s
    double bumpTime = 0.4;  // 一次颠簸的时长 s（前一半顶起，后一半下落）
    double joltAccel = 40.0;  // Tab 猛颠的竖直加速度峰值 m/s²
    double joltTime = 0.15;   // 一次猛颠的时长 s
};

// 纯计算：输入 → BoxInput。不依赖 GL，可单元测试
class BoxTestDriver {
public:
    void reset();
    void step(const core::InputState& in, const BoxTestParams& p, double dt);
    const box::BoxInput& output() const { return m_out; }

private:
    glm::dvec3 m_accel{0.0};  // 低通后的水平加速度
    double m_bumpT = -1.0;    // 当前这次颠簸已经过了多久 s；< 0 表示没有在颠
    double m_joltT = -1.0;    // 当前这次猛颠已经过了多久 s；< 0 表示没有在颠
    box::BoxInput m_out;
};

class BoxTestScene : public core::Scene {
public:
    BoxTestScene();
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;
    void debugUI() override;

private:
    BoxTestParams readParams() const;

    BoxTestDriver m_driver;
    box::BoxScene m_box;
    int m_restarts = 0;
    struct Cols {
        int ax = -1, ay = -1, az = -1, gx = -1, gy = -1, gz = -1, restarts = -1;
    } m_cols;
};

}  // namespace game
