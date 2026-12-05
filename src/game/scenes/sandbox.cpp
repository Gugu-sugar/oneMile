#include "game/scenes/sandbox.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {
namespace {

constexpr size_t kTrailLen = 200;
constexpr float kPixelsPerMeter = 30.0f;

double lerp(double a, double b, double t) { return a + (b - a) * t; }

glm::vec3 toVec3(const std::array<double, 3>& c) {
    return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}

}  // namespace

SandboxScene::SandboxScene() {
    // 登记可调参数：值以 config/tuning.json 为准，这里给的是默认值、范围和说明
    auto& t = core::Tuning::instance();
    t.def("sandbox.accel", 3.0, 0.0, 10.0, "油门加速度 m/s²");
    t.def("sandbox.brake", 5.0, 0.0, 20.0, "轻刹（S）减速度 m/s²");
    t.def("sandbox.hard_brake", 12.0, 0.0, 30.0, "急刹（空格）减速度 m/s²");
    t.def("sandbox.drag", 0.3, 0.0, 2.0, "线性阻力系数 1/s：松开油门后速度衰减的快慢");
    t.def("sandbox.turn_rate", 2.0, 0.0, 6.0, "满额转向角速度 rad/s");
    t.def("sandbox.turn_full_speed", 3.0, 0.1, 10.0, "速度达到多少 m/s 时转向达到满额（低速转不动）");
    t.defColor("sky.horizon", {0.62, 0.74, 0.86}, "背景渐变：地平线（屏幕底部）颜色");
    t.defColor("sky.zenith", {0.16, 0.30, 0.55}, "背景渐变：天顶（屏幕顶部）颜色");
    t.def("sky.vignette", 0.6, 0.0, 1.0, "暗角强度");
    reset();
}

SandboxScene::~SandboxScene() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
}

void SandboxScene::reset() {
    m_curr = State{};
    m_prev = m_curr;
    m_trail.clear();
}

void SandboxScene::registerMetrics(core::Metrics& m) {
    m_colX = m.column("sandbox.x");
    m_colY = m.column("sandbox.y");
    m_colHeading = m.column("sandbox.heading");
    m_colSpeed = m.column("sandbox.speed");
    m_colRestarts = m.column("sandbox.restarts");
}

void SandboxScene::fixedUpdate(const core::InputState& in, double dt) {
    using core::Key;
    if (in.wasPressed(Key::Restart)) {  // 用 pressed 而不是 down：按住 R 也只复位一次
        reset();
        ++m_restarts;
    }
    m_prev = m_curr;
    State& s = m_curr;
    const auto& t = core::Tuning::instance();

    // 纵向：油门 - 刹车 - 阻力。半隐式（辛）欧拉：先更新速度，再用新速度更新位置
    double a = 0.0;
    if (in.isDown(Key::Throttle)) a += t.f("sandbox.accel");
    if (in.isDown(Key::Brake)) a -= t.f("sandbox.brake");
    if (in.isDown(Key::HardBrake)) a -= t.f("sandbox.hard_brake");
    a -= t.f("sandbox.drag") * s.speed;
    s.speed = std::max(0.0, s.speed + a * dt);

    // 转向：低速时转不动（像骑车一样，停着拧车把不会转圈）
    const double steer = (in.isDown(Key::Left) ? 1.0 : 0.0) - (in.isDown(Key::Right) ? 1.0 : 0.0);
    s.heading += steer * t.f("sandbox.turn_rate") * std::min(1.0, s.speed / t.f("sandbox.turn_full_speed")) * dt;

    s.x += std::cos(s.heading) * s.speed * dt;
    s.y += std::sin(s.heading) * s.speed * dt;

    if (++m_steps % 6 == 0) {
        m_trail.push_back(s);
        if (m_trail.size() > kTrailLen) m_trail.pop_front();
    }
}

void SandboxScene::writeMetrics(core::Metrics& m) const {
    m.set(m_colX, m_curr.x);
    m.set(m_colY, m_curr.y);
    m.set(m_colHeading, m_curr.heading);
    m.set(m_colSpeed, m_curr.speed);
    m.set(m_colRestarts, m_restarts);
}

void SandboxScene::drawSky() {
    // GL 资源懒加载：第一次画的时候才创建，这样单元测试（没有 GL 上下文）也能构造场景
    if (!m_skyTried) {
        m_skyTried = true;
        m_sky.load("shaders/sky.vert", "shaders/sky.frag");
        glCreateVertexArrays(1, &m_vao);  // core profile 画任何东西都要绑一个 VAO，哪怕不用顶点数据
    }
    if (!m_sky.loaded()) return;
    const auto& t = core::Tuning::instance();
    m_sky.use();
    m_sky.set("uHorizon", toVec3(t.color("sky.horizon")));
    m_sky.set("uZenith", toVec3(t.color("sky.zenith")));
    m_sky.set("uVignette", static_cast<float>(t.f("sky.vignette")));
    glBindVertexArray(m_vao);
    glDisable(GL_DEPTH_TEST);
    glDrawArrays(GL_TRIANGLES, 0, 3);  // 全屏三角形，顶点由 sky.vert 用 gl_VertexID 生成
}

void SandboxScene::render(const core::RenderContext& ctx, double alpha) {
    if (m_post.begin(ctx.width, ctx.height)) {
        drawSky();
        m_post.resolveTo(0, 0, ctx.width, ctx.height);
    }

    // 渲染插值：画面落在两个物理步之间，按 alpha 混合，避免 144 Hz 显示器上的「一顿一顿」
    const double px = lerp(m_prev.x, m_curr.x, alpha);
    const double py = lerp(m_prev.y, m_curr.y, alpha);
    const double ph = lerp(m_prev.heading, m_curr.heading, alpha);

    // 相机跟随小球：世界坐标 → 屏幕坐标（屏幕 y 向下，所以取负）
    const ImVec2 center(ctx.width * 0.5f, ctx.height * 0.5f);
    auto toScreen = [&](double wx, double wy) {
        return ImVec2(center.x + static_cast<float>((wx - px) * kPixelsPerMeter),
                      center.y - static_cast<float>((wy - py) * kPixelsPerMeter));
    };

    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    // 1 米网格：小球不动、网格在动，就是「相机跟随」
    const ImU32 gridCol = IM_COL32(255, 255, 255, 40);
    const double halfW = ctx.width / kPixelsPerMeter * 0.5 + 1, halfH = ctx.height / kPixelsPerMeter * 0.5 + 1;
    for (double gx = std::floor(px - halfW); gx <= px + halfW; gx += 1.0)
        dl->AddLine(toScreen(gx, py - halfH), toScreen(gx, py + halfH), gridCol);
    for (double gy = std::floor(py - halfH); gy <= py + halfH; gy += 1.0)
        dl->AddLine(toScreen(px - halfW, gy), toScreen(px + halfW, gy), gridCol);

    for (size_t i = 1; i < m_trail.size(); ++i)
        dl->AddLine(toScreen(m_trail[i - 1].x, m_trail[i - 1].y), toScreen(m_trail[i].x, m_trail[i].y),
                    IM_COL32(255, 200, 80, 160), 2.0f);

    const ImVec2 c = toScreen(px, py);
    dl->AddCircleFilled(c, 12.0f, IM_COL32(230, 80, 60, 255));
    const ImVec2 tip(c.x + static_cast<float>(std::cos(ph)) * 22.0f, c.y - static_cast<float>(std::sin(ph)) * 22.0f);
    dl->AddLine(c, tip, IM_COL32(255, 255, 255, 255), 3.0f);
}

void SandboxScene::debugUI() {
    ImGui::SeparatorText("sandbox 测试场景");
    ImGui::Text("W 加速  S 轻刹  空格 急刹  A/D 转向  R 复位  F1 调参");
    ImGui::Text("位置 (%.2f, %.2f) m", m_curr.x, m_curr.y);
    ImGui::Text("速度 %.2f m/s   朝向 %.1f°", m_curr.speed, m_curr.heading * 57.29577951308232);
    ImGui::Text("复位次数 %d", m_restarts);
}

}  // namespace game
