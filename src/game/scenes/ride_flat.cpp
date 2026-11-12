#include "game/scenes/ride_flat.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {
namespace {

constexpr double kRadToDeg = 57.29577951308232;

glm::vec3 toVec3(const std::array<double, 3>& c) {
    return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}
double lerp(double a, double b, double t) { return a + (b - a) * t; }

// 方块车的零件（车身坐标系：原点在后轮着地点，x 右、y 上、车头朝 -z）。
// 只是占位造型，尺寸和颜色不影响模拟，所以没有放进 tuning。
struct Part {
    glm::vec3 center, size, color;
};
constexpr glm::vec3 kWheel(0.08f, 0.08f, 0.09f);
constexpr glm::vec3 kFrame(0.78f, 0.20f, 0.18f);
constexpr glm::vec3 kDark(0.15f, 0.15f, 0.17f);
constexpr glm::vec3 kRider(0.20f, 0.35f, 0.65f);
constexpr glm::vec3 kSkin(0.85f, 0.68f, 0.55f);
const Part kParts[] = {
    {{0.0f, 0.25f, 0.0f}, {0.09f, 0.5f, 0.5f}, kWheel},        // 后轮
    {{0.0f, 0.25f, -1.2f}, {0.09f, 0.5f, 0.5f}, kWheel},       // 前轮
    {{0.0f, 0.45f, -0.6f}, {0.30f, 0.22f, 1.25f}, kFrame},     // 车身踏板
    {{0.0f, 0.78f, -1.08f}, {0.14f, 0.70f, 0.14f}, kFrame},    // 车头立管
    {{0.0f, 1.14f, -1.05f}, {0.62f, 0.05f, 0.05f}, kDark},     // 车把
    {{0.0f, 0.74f, -0.38f}, {0.28f, 0.12f, 0.58f}, kDark},     // 座垫
    {{0.0f, 0.72f, 0.12f}, {0.30f, 0.05f, 0.50f}, kDark},      // 后货架
    {{0.0f, 1.22f, -0.48f}, {0.40f, 0.60f, 0.25f}, kRider},    // 骑手躯干
    {{0.0f, 1.66f, -0.50f}, {0.22f, 0.24f, 0.22f}, kSkin},     // 骑手头
};
constexpr glm::vec3 kBoxSize(0.46f, 0.46f, 0.46f);
constexpr glm::vec3 kBoxColor(0.95f, 0.75f, 0.10f);

}  // namespace

RideFlatScene::RideFlatScene() {
    auto& t = core::Tuning::instance();
    // 车辆参数：默认值取自 VehicleParams 的成员初始值，名字、范围、说明来自 vehicleParamSpecs()
    const ride::VehicleParams defaults;
    for (const auto& s : ride::vehicleParamSpecs()) t.def(s.key, defaults.*(s.member), s.min, s.max, s.desc);

    t.def("cam.distance", 5.0, 1.0, 20.0, "相机在车后方的水平距离 m");
    t.def("cam.height", 2.4, 0.2, 10.0, "相机离地高度 m");
    t.def("cam.look_height", 1.0, 0.0, 3.0, "相机注视点离地高度 m");
    t.def("cam.look_ahead", 3.0, 0.0, 15.0, "相机注视点在车前方多远 m");
    t.def("cam.yaw_tau", 0.35, 0.01, 2.0, "相机航向追随车头的时间常数 s（越大转弯时越能看到车的侧面）");
    t.def("cam.fov", 60.0, 30.0, 100.0, "垂直视角（度）");
    t.def("light.azimuth", 230.0, 0.0, 360.0, "太阳方位角（度，从 +X 轴逆时针，俯视）");
    t.def("light.elevation", 35.0, 5.0, 90.0, "太阳高度角（度）");
    t.defColor("light.sun", {1.0, 0.95, 0.85}, "太阳光颜色（也是强度）");
    t.defColor("light.ambient_sky", {0.35, 0.42, 0.55}, "环境光：朝上的面");
    t.defColor("light.ambient_ground", {0.18, 0.16, 0.14}, "环境光：朝下的面");
    t.defColor("ground.color", {0.32, 0.34, 0.33}, "地面底色");
    t.defColor("ground.line", {0.55, 0.58, 0.56}, "地面网格线颜色");
    t.def("fog.density", 0.006, 0.0, 0.05, "雾的浓度 1/m（雾色 = sky.horizon）");
    t.defColor("sky.horizon", {0.62, 0.74, 0.86}, "背景渐变：地平线（屏幕底部）颜色");
    t.defColor("sky.zenith", {0.16, 0.30, 0.55}, "背景渐变：天顶（屏幕顶部）颜色");
    t.def("sky.vignette", 0.6, 0.0, 1.0, "暗角强度");
    reset();
}

RideFlatScene::~RideFlatScene() {
    if (m_emptyVao) glDeleteVertexArrays(1, &m_emptyVao);
}

ride::VehicleParams RideFlatScene::readParams() const {
    // 每步都从 tuning 读一遍：改 json 或拖面板后立刻生效
    const auto& t = core::Tuning::instance();
    ride::VehicleParams p;
    for (const auto& s : ride::vehicleParamSpecs()) p.*(s.member) = t.f(s.key);
    return p;
}

void RideFlatScene::reset() {
    m_vehicle.reset();
    m_curr = m_vehicle.state();
    m_prev = m_curr;
    m_camYaw = m_camYawPrev = m_curr.heading;
}

void RideFlatScene::registerMetrics(core::Metrics& m) {
    auto& c = m_cols;
    c.x = m.column("ride.x");
    c.z = m.column("ride.z");
    c.heading = m.column("ride.heading");
    c.speed = m.column("ride.speed");
    c.kmh = m.column("ride.kmh");
    c.throttle = m.column("ride.throttle");
    c.brakeL = m.column("ride.brake_light");
    c.brakeH = m.column("ride.brake_hard");
    c.steer = m.column("ride.steer");
    c.leanDeg = m.column("ride.lean_deg");
    c.longAccel = m.column("ride.long_accel");
    // BoxInput（箱子坐标系：x 右、y 上、z 后）
    c.ax = m.column("box.ax");
    c.ay = m.column("box.ay");
    c.az = m.column("box.az");
    c.wx = m.column("box.wx");
    c.wy = m.column("box.wy");
    c.wz = m.column("box.wz");
    c.alx = m.column("box.alx");
    c.aly = m.column("box.aly");
    c.alz = m.column("box.alz");
    c.tiltDeg = m.column("box.tilt_deg");
    c.gx = m.column("box.geff_x");
    c.gy = m.column("box.geff_y");
    c.gz = m.column("box.geff_z");
    c.restarts = m.column("ride.restarts");
}

void RideFlatScene::fixedUpdate(const core::InputState& in, double dt) {
    using core::Key;
    if (in.wasPressed(Key::Restart)) {
        reset();
        ++m_restarts;
    }
    ride::VehicleControls c;
    c.throttle = in.isDown(Key::Throttle);
    c.brake = in.isDown(Key::Brake);
    c.hardBrake = in.isDown(Key::HardBrake);
    c.left = in.isDown(Key::Left);
    c.right = in.isDown(Key::Right);

    m_prev = m_curr;
    m_vehicle.step(c, readParams(), dt);
    m_curr = m_vehicle.state();

    // 相机航向一阶低通追随车头：转弯时相机慢半拍，能看到车身的侧面和倾斜
    const double tau = core::Tuning::instance().f("cam.yaw_tau");
    m_camYawPrev = m_camYaw;
    m_camYaw += (m_curr.heading - m_camYaw) * (1.0 - std::exp(-dt / tau));
}

void RideFlatScene::writeMetrics(core::Metrics& m) const {
    const auto& s = m_curr;
    const auto& b = m_vehicle.boxInput();
    const auto& c = m_cols;
    m.set(c.x, s.pos.x);
    m.set(c.z, s.pos.z);
    m.set(c.heading, s.heading);
    m.set(c.speed, s.speed);
    m.set(c.kmh, s.speed * 3.6);
    m.set(c.throttle, s.throttle);
    m.set(c.brakeL, s.brakeL);
    m.set(c.brakeH, s.brakeH);
    m.set(c.steer, s.steer);
    m.set(c.leanDeg, s.lean * kRadToDeg);
    m.set(c.longAccel, s.longAccel);
    m.set(c.ax, b.linAccel.x);
    m.set(c.ay, b.linAccel.y);
    m.set(c.az, b.linAccel.z);
    m.set(c.wx, b.angVel.x);
    m.set(c.wy, b.angVel.y);
    m.set(c.wz, b.angVel.z);
    m.set(c.alx, b.angAccel.x);
    m.set(c.aly, b.angAccel.y);
    m.set(c.alz, b.angAccel.z);
    m.set(c.tiltDeg, glm::angle(b.tilt) * kRadToDeg);
    const glm::vec3 g = b.effectiveGravity();
    m.set(c.gx, g.x);
    m.set(c.gy, g.y);
    m.set(c.gz, g.z);
    m.set(c.restarts, m_restarts);
}

void RideFlatScene::initGL() {
    m_glTried = true;
    m_sky.load("shaders/sky.vert", "shaders/sky.frag");
    m_lambert.load("shaders/lambert.vert", "shaders/lambert.frag");
    m_ground.load("shaders/lambert.vert", "shaders/ground.frag");  // 地面复用 lambert 的顶点着色器
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> i;
    gfx::Mesh::cubeData(v, i);
    m_cube.create(v, i);
    gfx::Mesh::planeData(2000.0f, v, i);
    m_plane.create(v, i);
    glCreateVertexArrays(1, &m_emptyVao);
}

void RideFlatScene::drawSky() {
    if (!m_sky.loaded()) return;
    const auto& t = core::Tuning::instance();
    m_sky.use();
    m_sky.set("uHorizon", toVec3(t.color("sky.horizon")));
    m_sky.set("uZenith", toVec3(t.color("sky.zenith")));
    m_sky.set("uVignette", static_cast<float>(t.f("sky.vignette")));
    glBindVertexArray(m_emptyVao);
    glDisable(GL_DEPTH_TEST);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void RideFlatScene::render(const core::RenderContext& ctx, double alpha) {
    if (!m_glTried) initGL();
    if (ctx.width <= 0 || ctx.height <= 0) return;
    const auto& t = core::Tuning::instance();

    drawSky();

    // ---- 渲染插值：画面落在两个物理步之间 ----
    ride::Vehicle::State s = m_curr;
    s.pos = glm::mix(m_prev.pos, m_curr.pos, alpha);
    s.heading = lerp(m_prev.heading, m_curr.heading, alpha);
    s.lean = lerp(m_prev.lean, m_curr.lean, alpha);
    const double camYaw = lerp(m_camYawPrev, m_camYaw, alpha);

    // ---- 相机：在车后上方，看向车前方一点（不跟随倾斜） ----
    const glm::vec3 carPos(s.pos);
    const glm::vec3 camFwd(-std::sin(camYaw), 0.0, -std::cos(camYaw));
    m_camera.fovYDeg = static_cast<float>(t.f("cam.fov"));
    m_camera.eye = carPos - camFwd * static_cast<float>(t.f("cam.distance")) +
                   glm::vec3(0, static_cast<float>(t.f("cam.height")), 0);
    m_camera.target = carPos + camFwd * static_cast<float>(t.f("cam.look_ahead")) +
                      glm::vec3(0, static_cast<float>(t.f("cam.look_height")), 0);
    const glm::mat4 viewProj =
        m_camera.proj(static_cast<float>(ctx.width) / static_cast<float>(ctx.height)) * m_camera.view();

    // ---- 光照参数（两个着色器共用） ----
    const double az = glm::radians(t.f("light.azimuth")), el = glm::radians(t.f("light.elevation"));
    const glm::vec3 lightDir(static_cast<float>(std::cos(el) * std::cos(az)), static_cast<float>(std::sin(el)),
                             static_cast<float>(-std::cos(el) * std::sin(az)));
    auto setCommon = [&](gfx::Shader& sh) {
        sh.use();
        sh.set("uViewProj", viewProj);
        sh.set("uLightDir", lightDir);
        sh.set("uSunColor", toVec3(t.color("light.sun")));
        sh.set("uAmbientSky", toVec3(t.color("light.ambient_sky")));
        sh.set("uAmbientGround", toVec3(t.color("light.ambient_ground")));
        sh.set("uCamPos", m_camera.eye);
        sh.set("uFogColor", toVec3(t.color("sky.horizon")));
        sh.set("uFogDensity", static_cast<float>(t.f("fog.density")));
    };

    glEnable(GL_DEPTH_TEST);  // 课上的 Z-buffer：每个像素只保留离相机最近的那个片元

    // ---- 地面：一块 2 km 的大平面，网格线在片元着色器里按世界坐标生成 ----
    if (m_ground.loaded()) {
        setCommon(m_ground);
        m_ground.set("uModel", glm::mat4(1.0f));
        m_ground.set("uColor", toVec3(t.color("ground.color")));
        m_ground.set("uLineColor", toVec3(t.color("ground.line")));
        m_plane.draw();
    }

    // ---- 方块车：每个零件的模型矩阵 = 车身变换（平移 · 航向 · 倾斜）× 零件变换（平移 · 缩放） ----
    if (m_lambert.loaded()) {
        setCommon(m_lambert);
        const glm::mat4 body = glm::translate(glm::mat4(1.0f), carPos) *
                               glm::mat4_cast(glm::quat(ride::Vehicle::orientationOf(s)));
        auto drawBox = [&](const glm::vec3& center, const glm::vec3& size, const glm::vec3& color) {
            const glm::mat4 model = body * glm::translate(glm::mat4(1.0f), center) * glm::scale(glm::mat4(1.0f), size);
            m_lambert.set("uModel", model);
            m_lambert.set("uColor", color);
            m_cube.draw();
        };
        for (const Part& p : kParts) drawBox(p.center, p.size, p.color);
        // 保温箱：位置与 BoxInput 计算用的箱子中心一致
        drawBox(glm::vec3(0.0f, static_cast<float>(t.f("ride.box_height")), static_cast<float>(t.f("ride.box_back"))),
                kBoxSize, kBoxColor);
    }
    glDisable(GL_DEPTH_TEST);  // 交还给 ImGui（它自己也会设置，这里只是保持状态整洁）
}

void RideFlatScene::debugUI() {
    const auto& s = m_curr;
    const auto& b = m_vehicle.boxInput();
    ImGui::SeparatorText("ride_flat");
    ImGui::Text("W 油门  S 轻刹  空格 急刹  A/D 转向  R 复位  F1 调参");
    ImGui::Text("车速 %.1f km/h   纵向加速度 %+.2f m/s²", s.speed * 3.6, s.longAccel);
    ImGui::ProgressBar(static_cast<float>(s.throttle), ImVec2(120, 0), "油门");
    ImGui::SameLine();
    ImGui::ProgressBar(static_cast<float>(std::max(s.brakeL, s.brakeH)), ImVec2(120, 0), s.brakeH > s.brakeL ? "急刹" : "轻刹");
    ImGui::Text("转向 %+.2f   倾角 %+.1f°", s.steer, s.lean * kRadToDeg);
    ImGui::Text("箱子加速度 (%+.2f, %+.2f, %+.2f) m/s²", b.linAccel.x, b.linAccel.y, b.linAccel.z);
    const glm::vec3 g = b.effectiveGravity();
    ImGui::Text("等效重力   (%+.2f, %+.2f, %+.2f) m/s²", g.x, g.y, g.z);
    ImGui::Text("复位次数 %d", m_restarts);
}

}  // namespace game
