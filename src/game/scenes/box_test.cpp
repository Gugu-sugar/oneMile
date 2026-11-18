#include "game/scenes/box_test.h"

#include <imgui.h>

#include <cmath>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {

void BoxTestDriver::reset() {
    m_accel = glm::dvec3(0.0);
    m_bumpT = -1.0;
    m_joltT = -1.0;
    m_out = box::BoxInput{};
}

void BoxTestDriver::step(const core::InputState& in, const BoxTestParams& p, double dt) {
    using core::Key;
    // 按键 → 目标加速度（箱子坐标系：x 右、y 上、z 后）
    glm::dvec3 target(0.0);
    if (in.isDown(Key::Throttle)) target.z -= p.forward;  // 向前加速 = 朝 -z
    if (in.isDown(Key::Brake)) target.z += p.forward;     // 刹车 = 朝 +z
    if (in.isDown(Key::Left)) target.x -= p.lateral;      // 左转：向心加速度指向弯心（左）
    if (in.isDown(Key::Right)) target.x += p.lateral;
    // 一阶低通，精确指数形式：结果与步长无关
    m_accel += (target - m_accel) * (1.0 - std::exp(-dt / p.tau));

    // 颠簸（T006 修订）：过一个坑的竖直加速度，a_y(t) = A·sin(2πt/T)，一个周期。
    //   前半周 a_y > 0：箱子被往上顶，g_eff 变大（东西变重）；
    //   后半周 a_y < 0：箱子下落，g_eff 变小（A = 9.81 时最低点刚好失重）。
    //   一个周期积分为 0，所以颠完之后箱子的竖直速度回到 0。
    // 以前空格只产生向上的加速度（只会变重），演示不了「颠起来」
    if (in.isDown(Key::HardBrake) && m_bumpT < 0.0) m_bumpT = 0.0;
    double ay = 0.0;
    if (m_bumpT >= 0.0) {
        ay = p.vertical * std::sin(2.0 * 3.14159265358979323846 * m_bumpT / p.bumpTime);
        m_bumpT += dt;
        if (m_bumpT >= p.bumpTime) m_bumpT = -1.0;  // 这次颠完；还按着的话下一步重新开始
    }
    // 猛颠（T007）：同样是一个正弦周期，只是又短又狠。后半周向下的加速度超过 g，薯条离开盒底
    if (in.isDown(Key::LookBox) && m_joltT < 0.0) m_joltT = 0.0;
    if (m_joltT >= 0.0) {
        ay += p.joltAccel * std::sin(2.0 * 3.14159265358979323846 * m_joltT / p.joltTime);
        m_joltT += dt;
        if (m_joltT >= p.joltTime) m_joltT = -1.0;
    }
    m_out.linAccel = glm::vec3(static_cast<float>(m_accel.x), static_cast<float>(ay), static_cast<float>(m_accel.z));
}

BoxTestScene::BoxTestScene() {
    auto& t = core::Tuning::instance();
    const BoxTestParams d;
    t.def("boxtest.forward", d.forward, 0.0, 15.0, "box_test：W/S 产生的前后加速度 m/s²");
    t.def("boxtest.lateral", d.lateral, 0.0, 15.0, "box_test：A/D 产生的左右加速度 m/s²");
    t.def("boxtest.vertical", d.vertical, 0.0, 20.0, "box_test：空格颠簸的竖直加速度峰值 m/s²（9.81 时下落段刚好失重）");
    t.def("boxtest.bump_time", d.bumpTime, 0.05, 2.0, "box_test：一次颠簸的时长 s（前一半顶起，后一半下落）");
    t.def("boxtest.tau", d.tau, 0.005, 1.0, "box_test：加速度跟随按键的时间常数 s");
    t.def("boxtest.jolt_accel", d.joltAccel, 0.0, 100.0, "box_test：Tab 猛颠的竖直加速度峰值 m/s²（超过 9.81 薯条才离开盒底）");
    t.def("boxtest.jolt_time", d.joltTime, 0.05, 1.0, "box_test：一次猛颠的时长 s（前一半顶起，后一半下落）");
    m_driver.reset();
    m_box.reset();
}

BoxTestParams BoxTestScene::readParams() const {
    const auto& t = core::Tuning::instance();
    return {t.f("boxtest.forward"), t.f("boxtest.lateral"), t.f("boxtest.vertical"), t.f("boxtest.tau"),
            t.f("boxtest.bump_time"), t.f("boxtest.jolt_accel"), t.f("boxtest.jolt_time")};
}

void BoxTestScene::registerMetrics(core::Metrics& m) {
    m_cols.ax = m.column("box.ax");
    m_cols.ay = m.column("box.ay");
    m_cols.az = m.column("box.az");
    m_cols.gx = m.column("box.geff_x");
    m_cols.gy = m.column("box.geff_y");
    m_cols.gz = m.column("box.geff_z");
    m_cols.restarts = m.column("boxtest.restarts");
    m_box.registerMetrics(m);
}

void BoxTestScene::fixedUpdate(const core::InputState& in, double dt) {
    if (in.wasPressed(core::Key::Restart)) {
        m_driver.reset();
        m_box.reset();
        ++m_restarts;
    }
    m_driver.step(in, readParams(), dt);
    m_box.step(m_driver.output(), dt);
}

void BoxTestScene::writeMetrics(core::Metrics& m) const {
    const auto& b = m_driver.output();
    const glm::vec3 g = b.effectiveGravity();
    m.set(m_cols.ax, b.linAccel.x);
    m.set(m_cols.ay, b.linAccel.y);
    m.set(m_cols.az, b.linAccel.z);
    m.set(m_cols.gx, g.x);
    m.set(m_cols.gy, g.y);
    m.set(m_cols.gz, g.z);
    m.set(m_cols.restarts, m_restarts);
    m_box.writeMetrics(m);
}

void BoxTestScene::render(const core::RenderContext& ctx, double alpha) {
    // 只有箱子：箱子视口占满整个窗口（FBO 与窗口同尺寸，投影按窗口宽高比，不拉伸）
    m_box.renderTo(0, 0, ctx.width, ctx.height, alpha);
}

void BoxTestScene::debugUI() {
    const auto& b = m_driver.output();
    const glm::vec3 g = b.effectiveGravity();
    ImGui::SeparatorText("box_test");
    ImGui::Text("W 前加速  S 刹车  A/D 左/右转  空格 颠簸  Tab 猛颠  R 复位  F1 调参");
    ImGui::Text("箱子加速度 (%+.2f, %+.2f, %+.2f) m/s²", b.linAccel.x, b.linAccel.y, b.linAccel.z);
    ImGui::Text("等效重力   (%+.2f, %+.2f, %+.2f) m/s²", g.x, g.y, g.z);
    ImGui::Text("|g_eff| = %.2f m/s²，偏离竖直 %.1f°", glm::length(g),
                glm::degrees(std::acos(glm::clamp(-g.y / glm::length(g), -1.0f, 1.0f))));
    ImGui::Text("汤剩余 %.1f%%（%.0f mL）", m_box.soupFraction() * 100.0, m_box.soupVolume() * 1e6);
    ImGui::Text("薯条在盒内 %d / %d，醒着 %d", m_box.fries().inTrayCount(), static_cast<int>(m_box.fries().bodies().size()),
                m_box.fries().awakeCount());
    ImGui::TextDisabled("坐标：x 右、y 上、z 后（车头朝 -z）");
}

}  // namespace game
