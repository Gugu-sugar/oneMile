#include "game/scenes/box_test.h"

#include <imgui.h>

#include <cmath>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {

void BoxTestDriver::reset() {
    m_accel = glm::dvec3(0.0);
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
    if (in.isDown(Key::HardBrake)) target.y += p.vertical;  // 颠簸：箱子被往上顶
    // 一阶低通，精确指数形式：结果与步长无关
    m_accel += (target - m_accel) * (1.0 - std::exp(-dt / p.tau));
    m_out.linAccel = glm::vec3(m_accel);
}

BoxTestScene::BoxTestScene() {
    auto& t = core::Tuning::instance();
    const BoxTestParams d;
    t.def("boxtest.forward", d.forward, 0.0, 15.0, "box_test：W/S 产生的前后加速度 m/s²");
    t.def("boxtest.lateral", d.lateral, 0.0, 15.0, "box_test：A/D 产生的左右加速度 m/s²");
    t.def("boxtest.vertical", d.vertical, 0.0, 20.0, "box_test：空格产生的竖直（颠簸）加速度 m/s²");
    t.def("boxtest.tau", d.tau, 0.005, 1.0, "box_test：加速度跟随按键的时间常数 s");
    m_driver.reset();
    m_box.reset();
}

BoxTestParams BoxTestScene::readParams() const {
    const auto& t = core::Tuning::instance();
    return {t.f("boxtest.forward"), t.f("boxtest.lateral"), t.f("boxtest.vertical"), t.f("boxtest.tau")};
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
    ImGui::Text("W 前加速  S 刹车  A/D 左/右转  空格 颠簸  R 复位  F1 调参");
    ImGui::Text("箱子加速度 (%+.2f, %+.2f, %+.2f) m/s²", b.linAccel.x, b.linAccel.y, b.linAccel.z);
    ImGui::Text("等效重力   (%+.2f, %+.2f, %+.2f) m/s²", g.x, g.y, g.z);
    ImGui::Text("|g_eff| = %.2f m/s²，偏离竖直 %.1f°", glm::length(g),
                glm::degrees(std::acos(glm::clamp(-g.y / glm::length(g), -1.0f, 1.0f))));
    ImGui::Text("汤剩余 %.1f%%（%.0f mL）", m_box.soupFraction() * 100.0, m_box.soup().volume(box::BoxScene::readBowlShape()) * 1e6);
    ImGui::TextDisabled("坐标：x 右、y 上、z 后（车头朝 -z）");
}

}  // namespace game
