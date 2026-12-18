#include "game/scenes/ride_flat.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/metrics.h"
#include "core/tuning.h"
#include "gfx/color.h"

namespace game {
namespace {

constexpr double kRadToDeg = 57.29577951308232;

glm::vec3 toVec3(const std::array<double, 3>& c) {
    return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}
double lerp(double a, double b, double t) { return a + (b - a) * t; }

// 方块车的零件（车身坐标系：原点在后轮着地点，x 右、y 上、车头朝 -z）。
// 只是占位造型，尺寸和颜色不影响模拟，所以没有放进 tuning。
// T018：玩家的零件（车轮、车身、骑手……）换成 game/rider_rig 的零件树，这里只剩配色
constexpr glm::vec3 kWheel(0.08f, 0.08f, 0.09f);
constexpr glm::vec3 kFrame(0.78f, 0.20f, 0.18f);
constexpr glm::vec3 kDark(0.15f, 0.15f, 0.17f);
constexpr glm::vec3 kRider(0.20f, 0.46f, 0.84f);
constexpr glm::vec3 kPants(0.18f, 0.20f, 0.28f);
constexpr glm::vec3 kSkin(0.85f, 0.68f, 0.55f);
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
    t.def("cam.height_tau", 0.3, 0.01, 2.0, "相机高度跟随车身起伏的时间常数 s（T012：越大过减速带时画面越稳）");
    t.def("light.azimuth", 219.922, 0.0, 360.0, "太阳方位角（度，从 +X 轴逆时针，俯视）");  // T021 人调：230 → 219.922
    t.def("light.elevation", 60.564, 5.0, 90.0, "太阳高度角（度）");  // T021 人调：35 → 60.564（有了影子后街道太暗）
    t.defColor("light.sun", {1.0, 0.95, 0.85}, "太阳光颜色（sRGB；T019 起亮度由 light.sun_intensity 决定）");
    t.defColor("light.ambient_sky", {0.35, 0.42, 0.55}, "环境光：朝上的面（sRGB；T019 起再乘 light.ambient_intensity）");
    t.defColor("light.ambient_ground", {0.18, 0.16, 0.14}, "环境光：朝下的面（sRGB；T019 起再乘 light.ambient_intensity）");
    // T019（D077）：颜色一律当 sRGB 解码成线性，亮度单独用倍数调。漫反射有 1/π，所以太阳约 π 倍才和以前一样亮
    t.def("light.sun_intensity", 3.14, 0.0, 20.0, "太阳辐照度倍数（T019，线性）：E = 解码后的 light.sun × 它。约 π 时和改前的亮度相当");
    t.def("light.ambient_intensity", 2.0, 0.0, 5.0, "环境光倍数（T019，线性）：解码后的 light.ambient_* × 它。2.0 时阴影面的亮度和偏蓝程度和改前接近（在线性空间里相加，环境光占的比重比以前小）");
    t.def("sky.intensity", 1.0, 0.0, 5.0, "天空亮度倍数（T019，线性）：解码后的天空颜色 × 它；雾色跟着变");
    t.def("post.emissive", 1.0, 0.0, 20.0, "自发光的亮度倍数（T019）：亮着的红绿灯格、刹车灯 = 颜色 × 它。> 1 时 ACES 会把亮红推向橙色（2.0 时红灯像黄灯），所以默认 1；W5 泛光另外处理");
    // T019 材质（PBR 的粗糙度 0 镜面 .. 1 哑光、金属度 0 非金属 .. 1 金属）。城市低多边形：没有贴图，一次 draw call 一种（D012）
    t.def("mat.rough", 0.85, 0.045, 1.0, "默认粗糙度（T019）：楼房、路面、杂物、骑手群等没有单独设的物体");
    t.def("mat.car_paint_rough", 0.3, 0.045, 1.0, "汽车车漆的粗糙度（T019）：越小高光越小越亮");
    t.def("mat.car_glass_rough", 0.08, 0.045, 1.0, "汽车车窗的粗糙度（T019）");
    t.def("mat.frame_rough", 0.35, 0.045, 1.0, "玩家电瓶车车架的粗糙度（T019）");
    t.def("mat.frame_metal", 0.8, 0.0, 1.0, "玩家电瓶车车架的金属度（T019）");
    t.def("mat.helmet_rough", 0.3, 0.045, 1.0, "玩家头盔、保温箱外壳的粗糙度（T019，塑料壳）");
    // T021 阴影（tech-spec §6：一张方向光阴影图，正交投影跟随玩家，带 PCF）
    // size、radius、ahead、depth_extra、pcf 的默认值是人 12/6 手调的（tuning.json 里 _owner = human）
    t.def("shadow.enabled", 1.0, 0.0, 1.0, "1 = 太阳投影子（T021）；0 = 关掉，画面和 T019 一样");
    t.def("shadow.size", 5980.638, 512.0, 8192.0, "阴影图边长（纹素，T021）：越大影子边缘越细，显存 = 边长² × 4 字节");
    t.def("shadow.radius", 68.794, 20.0, 400.0, "阴影图覆盖的半宽 m（T021，在太阳的视角里量）：越大影子画得越远，但每个纹素越粗");
    t.def("shadow.ahead", 0.502, 0.0, 1.0, "阴影图中心放在玩家前方 ahead × radius 处（T021）：相机看的是前方，身后不用覆盖那么多");
    t.def("shadow.depth_extra", 252.918, 0.0, 1000.0, "阴影图往太阳方向额外留的深度 m（T021）：要大于最高的楼，否则远处高楼的影子会缺一截");
    t.def("shadow.normal_offset", 1.5, 0.0, 8.0, "法线偏移（纹素，T021）：采样点沿法线往外推多少。太小受光面出条纹（acne），太大影子和物体脱开");
    t.def("shadow.bias_cm", 2.0, 0.0, 50.0, "深度偏移 cm（T021）：比较深度时再让一点，吃掉浮点误差");
    t.def("shadow.pcf", 0.949, 0.0, 4.0, "PCF 采样间距（纹素，T021）：3×3 次采样之间隔多远。越大影子边越软；0 = 只有硬件的 2×2");
    t.defColor("ground.color", {0.32, 0.34, 0.33}, "地面底色");
    t.defColor("ground.line", {0.55, 0.58, 0.56}, "地面网格线颜色");
    t.def("fog.density", 0.006, 0.0, 0.05, "雾的浓度 1/m（雾色 = sky.horizon）");
    t.defColor("sky.horizon", {0.62, 0.74, 0.86}, "背景渐变：地平线（屏幕底部）颜色");
    t.defColor("sky.zenith", {0.16, 0.30, 0.55}, "背景渐变：天顶（屏幕顶部）颜色");
    t.def("sky.vignette", 0.6, 0.0, 1.0, "暗角强度（屏幕空间的效果，T020 起只在 ibl.enabled = 0 的旧天空里用）");
    // T020 天空盒（D082：沿用 sky.horizon / zenith，按真实仰角渐变）+ IBL
    t.def("sky.blend_pow", 0.15, 0.05, 2.0, "天空盒的渐变（T020）：t = (仰角 / 90°)^它，再 smoothstep。越小离地平线越近就到天顶的深蓝；1 = 按仰角均匀过渡");
    t.def("sky.sun_disk", 30.0, 0.0, 200.0, "天空盒里太阳圆盘的亮度（T020，× 太阳颜色，线性）。只给眼睛看，不进 IBL");
    t.def("sky.sun_size", 0.666, 0.1, 5.0, "太阳圆盘的角半径（度，T020）。真实约 0.27°，放大一点才看得见");  // T020 人调：0.8 → 0.666
    t.def("sky.glow", 0.152, 0.0, 5.0, "太阳光晕的亮度（T020，× 太阳颜色）：太阳周围一圈发白发亮（大气散射的近似）");
    t.def("sky.glow_pow", 655.144, 1.0, 2000.0, "太阳光晕的集中程度（T020）：(视线·太阳)^它，越大光晕越小");  // T020 人调：glow 0.6 → 0.152、glow_pow 64 → 655.144（光晕更淡、更集中）
    t.def("ibl.enabled", 1.0, 0.0, 1.0, "1 = 天空盒 + IBL 环境光（T020）；0 = T019 的屏幕渐变天空 + 半球光（对比用）");
    t.def("ibl.diffuse", 0.75, 0.0, 5.0, "IBL 漫反射环境光倍数（T020）：再乘 light.ambient_intensity。0.75 时阴影面的亮度和改前（T021）相同（截图区域平均）");
    t.def("ibl.specular", 1.0, 0.0, 5.0, "IBL 镜面环境光（天空的倒影）倍数（T020），再乘 light.ambient_intensity");
    t.def("ibl.saturation", 0.5, 0.0, 1.0, "环境光的饱和度（T020，D082）：1 = 天空原本的颜色，0 = 灰。天空很蓝，按原样照亮城市会发蓝；只作用于照明，天空盒不受影响");
    t.def("ibl.ground_bounce", 1.0, 0.0, 3.0, "IBL 源图里地平线以下（被太阳照着的地面）的亮度倍数（T020）：越大朝下、朝侧面的面收到的暖灰色反光越多");
    t.def("ibl.sky_size", 512.0, 64.0, 2048.0, "天空盒 cubemap 的边长（T020）");
    t.def("ibl.prefilter_samples", 512.0, 32.0, 4096.0, "预滤波环境图每个纹素的样本数（T020）：越多越平滑，预计算越慢");
    t.def("ibl.test_spheres", 0.0, 0.0, 1.0, "1 = 在车前方画两排测试球（T020，上排金属、下排非金属，粗糙度从左到右 0 → 1）");
    const ui::LayoutParams lp;
    t.def("layout.right_frac", lp.rightFrac, 0.1, 0.6, "右栏（手机 + 保温箱）占窗口宽度的比例");
    t.def("layout.phone_frac", lp.phoneFrac, 0.1, 0.9, "手机面板占右栏高度的比例（其余是保温箱）");
    t.def("layout.gap", lp.gap, 0.0, 32.0, "各块之间的缝隙（像素）");
    // T027 结算动画参数
    t.def("settle.cam_side", 2.2, 0.5, 8.0, "下车相机在车右侧的起始距离 m，转向箱口时逐渐靠近");
    t.def("settle.cam_up", 1.55, 0.3, 5.0, "下车相机起始高度 m，靠近箱口时逐渐抬高");
    t.def("settle.cam_back", 1.9, 0.0, 6.0, "下车相机在车后方的起始距离 m，随后绕向车前");
    t.def("settle.cam_fov", 50.0, 20.0, 90.0, "结算相机的垂直视角（度）");
    t.def("settle.anim_s", 1.8, 0.5, 5.0, "下车开箱动画总时长 s（前 65% 下车走到车尾，后 35% 掀盖）");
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
    m_vehicle.reset(m_startPos, m_startHeading);  // T013：回到本单起点（旧场景是原点、航向 0，和以前一样）
    resetBoxForRestart();  // T026：默认 m_box.reset()
    m_curr = m_vehicle.state();
    m_prev = m_curr;
    m_camYaw = m_camYawPrev = m_curr.heading;
    m_camY = m_camYPrev = m_curr.pos.y;
    m_restGap = -1.0;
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
    // T003b 倾角动力学：倾角速度（度/秒）、曲率（1/m）、是否正在单脚撑地、撑地次数、冲击强度
    c.leanRate = m.column("ride.lean_rate");
    c.curvature = m.column("ride.curvature");
    c.foot = m.column("ride.foot");
    c.footCount = m.column("ride.foot_count");
    c.impulse = m.column("box.impulse");
    m_box.registerMetrics(m);  // 汤：soup.*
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
    c.brakePressed = in.wasPressed(Key::Brake);  // T011：停稳后再按 S 进入推车模式
    beforeVehicleStep(c, dt);                     // T012：测试跑道在这里自动驾驶（默认不改）

    m_prev = m_curr;
    // T011：没有障碍物的场景传 nullptr，不做碰撞；T012：没有路面的场景传 nullptr，不做悬挂
    m_vehicle.step(c, readParams(), dt, obstacles(), road(), movers(), dynBodies());
    m_curr = m_vehicle.state();
    // T018（只给画面用）：车轮滚过的距离 = 这一步的位移在车头方向上的分量；撑地开始那一步记下伸哪条腿
    m_wheelDistPrev = m_wheelDist;
    m_wheelDist += (m_curr.pos.x - m_prev.pos.x) * -std::sin(m_curr.heading) +
                   (m_curr.pos.z - m_prev.pos.z) * -std::cos(m_curr.heading);
    if (m_curr.footCount != m_prev.footCount) m_footSide = m_curr.lean > 0 ? -1 : 1;  // 倾角 > 0 = 向左倒 → 伸左腿
    m_box.step(m_vehicle.boxInput(), dt);  // 车 → 箱子：单向耦合，箱子不反过来影响车
    if (m_restGap < 0) m_restGap = m_box.warningGap();  // T013：余量条的满格（只给画面用）

    // 相机航向一阶低通追随车头：转弯时相机慢半拍，能看到车身的侧面和倾斜
    const double tau = core::Tuning::instance().f("cam.yaw_tau");
    m_camYawPrev = m_camYaw;
    m_camYaw += (m_curr.heading - m_camYaw) * (1.0 - std::exp(-dt / tau));
    // T012：相机高度也低通追随车身起伏（平地上车身高度恒为 0，相机和以前完全一样）
    const double tauY = core::Tuning::instance().f("cam.height_tau");
    m_camYPrev = m_camY;
    m_camY += (m_curr.pos.y - m_camY) * (1.0 - std::exp(-dt / tauY));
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
    m.set(c.leanRate, s.leanRate * kRadToDeg);
    m.set(c.curvature, s.curvature);
    m.set(c.foot, s.footTimer > 0 ? 1.0 : 0.0);
    m.set(c.footCount, s.footCount);
    m.set(c.impulse, b.impulse);
    m_box.writeMetrics(m);
}

void RideFlatScene::initGL() {
    m_glTried = true;
    m_lambert.load("shaders/lambert.vert", "shaders/lambert.frag");
    m_shellFoil.load("shaders/box_mat.vert", "shaders/box_mat.frag");
    m_ground.load("shaders/lambert.vert", "shaders/ground.frag");  // 地面复用 lambert 的顶点着色器
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> i;
    gfx::Mesh::cubeData(v, i);
    m_cube.create(v, i);
    cylinderData(12, v, i);
    m_cyl.create(v, i);
    m_playerMeshes.create();
    gfx::Mesh::planeData(2000.0f, v, i);
    m_plane.create(v, i);
    glCreateVertexArrays(1, &m_emptyVao);
}

void RideFlatScene::updateSkyAndIbl() {
    const auto& t = core::Tuning::instance();
    m_iblU.on = t.f("ibl.enabled") > 0.5;
    if (!m_iblU.on) return;
    // ---- 程序化天空的参数（D082）。太阳方向、颜色和直射光是同一个 ----
    gfx::Sky::Params p;
    p.horizon = toVec3(t.color("sky.horizon"));
    p.zenith = toVec3(t.color("sky.zenith"));
    p.intensity = static_cast<float>(t.f("sky.intensity"));
    p.blendPow = static_cast<float>(t.f("sky.blend_pow"));
    p.sunDir = m_frame.lightDir;
    p.sunColor = gfx::srgbToLinear(toVec3(t.color("light.sun")));
    p.sunDisk = static_cast<float>(t.f("sky.sun_disk"));
    p.sunSizeDeg = static_cast<float>(t.f("sky.sun_size"));
    p.glow = static_cast<float>(t.f("sky.glow"));
    p.glowPow = static_cast<float>(t.f("sky.glow_pow"));
    p.size = static_cast<int>(std::lround(t.f("ibl.sky_size")));
    // 地平线以下 = 被太阳照着的地面：Lambert 出射亮度 = albedo / π × E_sun × sin(高度角)
    const glm::vec3 eSun = p.sunColor * static_cast<float>(t.f("light.sun_intensity"));
    const float sinEl = std::max(m_frame.lightDir.y, 0.0f);
    p.below = gfx::srgbToLinear(toVec3(t.color("ground.color"))) * eSun * (sinEl / 3.14159265f) *
              static_cast<float>(t.f("ibl.ground_bounce"));
    if (m_sky.update(p)) {
        gfx::Ibl::Sizes sz;
        sz.samples = static_cast<int>(std::lround(t.f("ibl.prefilter_samples")));
        m_ibl.build(m_sky.iblSource(), sz, "城市");
    }
    m_post.rebind();  // 烘焙会换帧缓冲：回到 HDR 画布（不清屏）
    // ---- 各着色器的参数：环境光整体强度仍由人定的 light.ambient_intensity 决定 ----
    const float ambI = static_cast<float>(t.f("light.ambient_intensity"));
    m_iblU.on = m_ibl.ready();
    m_iblU.diffuse = ambI * static_cast<float>(t.f("ibl.diffuse"));
    m_iblU.specular = ambI * static_cast<float>(t.f("ibl.specular"));
    m_iblU.saturation = static_cast<float>(t.f("ibl.saturation"));
    m_iblU.maxMip = m_ibl.maxMip();
}

void RideFlatScene::drawSky() {
    const auto& t = core::Tuning::instance();
    if (m_iblU.on && m_sky.ready()) {
        // 天空盒：调试视图换了相机也照样对（用的是这一帧实际的 viewProj 和相机位置）
        m_sky.drawCube(glm::inverse(m_frame.viewProj), m_frame.eye);
        return;
    }
    m_sky.drawGradient(toVec3(t.color("sky.horizon")), toVec3(t.color("sky.zenith")),
                       static_cast<float>(t.f("sky.vignette")), static_cast<float>(t.f("sky.intensity")));
}

void RideFlatScene::drawTestSpheres(const glm::vec3& carPos, const glm::vec3& camFwd) {
    if (!m_lambert.loaded()) return;
    if (!m_sphere.valid()) {
        // 经纬球：16 圈 × 32 段，法线 = 位置（单位球）
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> idx;
        const int rings = 16, segs = 32;
        for (int i = 0; i <= rings; ++i)
            for (int j = 0; j <= segs; ++j) {
                const float th = 3.14159265f * static_cast<float>(i) / rings, ph = 6.2831853f * static_cast<float>(j) / segs;
                const glm::vec3 p(std::sin(th) * std::cos(ph), std::cos(th), std::sin(th) * std::sin(ph));
                v.push_back({p * 0.5f, p});
            }
        for (int i = 0; i < rings; ++i)
            for (int j = 0; j < segs; ++j) {
                const auto a = static_cast<uint32_t>(i * (segs + 1) + j), b = a + static_cast<uint32_t>(segs + 1);
                idx.insert(idx.end(), {a, a + 1, b, a + 1, b + 1, b});
            }
        m_sphere.create(v, idx);
    }
    applyFrameUniforms(m_lambert);
    const glm::vec3 right = glm::normalize(glm::cross(camFwd, glm::vec3(0, 1, 0)));
    const glm::vec3 base = carPos + camFwd * 4.5f;
    const int n = 6;
    for (int row = 0; row < 2; ++row)
        for (int k = 0; k < n; ++k) {
            const float rough = static_cast<float>(k) / static_cast<float>(n - 1);
            const glm::vec3 c = base + right * ((static_cast<float>(k) - 0.5f * (n - 1)) * 0.75f) +
                                glm::vec3(0.0f, row == 0 ? 1.55f : 0.55f, 0.0f);
            m_lambert.set("uRoughness", rough);
            m_lambert.set("uMetallic", row == 0 ? 1.0f : 0.0f);
            m_lambert.set("uColor", row == 0 ? glm::vec3(0.95f, 0.93f, 0.88f) : glm::vec3(0.85f, 0.25f, 0.2f));
            m_lambert.set("uModel", glm::translate(glm::mat4(1.0f), c) * glm::scale(glm::mat4(1.0f), glm::vec3(0.6f)));
            m_sphere.draw();
        }
    m_lambert.set("uRoughness", static_cast<float>(core::Tuning::instance().f("mat.rough")));
    m_lambert.set("uMetallic", 0.0f);
}

void RideFlatScene::render(const core::RenderContext& ctx, double alpha) {
    if (!m_glTried) initGL();
    if (ctx.width <= 0 || ctx.height <= 0) return;
    const auto& t = core::Tuning::instance();

    // ---- 三栏布局（D012）与 T027 结算放大平滑过渡 ----
    ui::LayoutParams lp;
    lp.rightFrac = t.f("layout.right_frac");
    lp.phoneFrac = t.f("layout.phone_frac");
    lp.gap = static_cast<int>(std::lround(t.f("layout.gap")));
    m_rideLayout = ui::computeSettleLayout(glm::smoothstep(0.f, 1.f, m_settleZoomT), ctx.width, ctx.height, lp);
    const auto& L = m_rideLayout;
    const bool rideReady = !L.ride.empty() && m_post.begin(L.ride.w, L.ride.h);
    if (rideReady) drawRide(L.ride, alpha);

    // 观察窗中把城市变换到箱内坐标系。路面、车体、餐品共用同一个深度缓冲。
    box::BoxScene::Surroundings scene{m_eyeInBox, [&](const glm::mat4& vp, const glm::vec3& eye, const std::function<void()>& contents) {
        const auto saved = m_frame;
        m_frame.viewProj = m_frame.cullViewProj = m_frame.rideViewProj = vp * glm::inverse(m_boxWorld);
        m_frame.eye = m_frame.rideEye = glm::vec3(m_boxWorld * glm::vec4(eye,1));
        glEnable(GL_DEPTH_TEST);
        drawGround();
        drawPlayer(m_renderState, alpha, contents);
        m_frame = saved;
    }};
    if (!L.box.empty()) m_box.renderTo(L.box.x, L.box.y, L.box.w, L.box.h, alpha, rideReady ? &scene : nullptr);

    // 等箱内这一帧的灯光、阴影和湿痕就绪，再补画左窗的餐品。保留原车体深度。
    if (rideReady) {
        if (m_lidAngleDeg > 0.f) {
            m_post.rebind();
            const auto eye = glm::vec3(glm::inverse(m_boxWorld) * glm::vec4(m_frame.eye,1));
            m_box.drawCargo(m_frame.viewProj * m_boxWorld, eye, alpha);
        }
        m_post.resolveTo(L.ride.x, L.ride.y, L.ride.w, L.ride.h);
    }
    glViewport(0, 0, ctx.width, ctx.height);
    if (!L.phone.empty()) drawPhonePanel(L.phone, ctx.height);
    if (!m_settling && !L.ride.empty()) drawRideHud(L.ride, ctx.height, alpha);
}

void RideFlatScene::drawRide(const ui::Rect& r, double alpha) {
    const auto& t = core::Tuning::instance();
    // 视口已经是整张 HDR 画布（m_post.begin 设的，和左格一样大）：NDC 的 [-1,1]² 映射到画布，
    // 最后再 1:1 贴到左格。天空的全屏三角形也就只铺满左格。T020：天空要用相机，挪到相机定好之后画

    // ---- 渲染插值：画面落在两个物理步之间 ----
    ride::Vehicle::State s = m_curr;
    s.pos = glm::mix(m_prev.pos, m_curr.pos, alpha);
    s.heading = lerp(m_prev.heading, m_curr.heading, alpha);
    s.lean = lerp(m_prev.lean, m_curr.lean, alpha);
    s.pitch = lerp(m_prev.pitch, m_curr.pitch, alpha);  // T012
    m_renderState = s;
    const double camYaw = lerp(m_camYawPrev, m_camYaw, alpha);

    // ---- 相机：在车后上方，看向车前方一点（不跟随倾斜） ----
    // T012：相机的高度用低通后的车身高度（camPos），不跟着每一下颠簸抖；车本身照实际位置画
    const glm::vec3 carPos(s.pos);
    const glm::vec3 camPos(carPos.x, static_cast<float>(lerp(m_camYPrev, m_camY, alpha)), carPos.z);
    const glm::vec3 camFwd(-std::sin(camYaw), 0.0, -std::cos(camYaw));
    m_camera.fovYDeg = static_cast<float>(t.f("cam.fov"));
    m_camera.eye = camPos - camFwd * static_cast<float>(t.f("cam.distance")) +
                   glm::vec3(0, static_cast<float>(t.f("cam.height")), 0);
    m_camera.target = camPos + camFwd * static_cast<float>(t.f("cam.look_ahead")) +
                      glm::vec3(0, static_cast<float>(t.f("cam.look_height")), 0);
    // T011：车和相机之间隔着楼时把相机拉近（默认不改）。起点取车上方 look_height 处
    m_camera.eye = clipCamera(camPos + glm::vec3(0, static_cast<float>(t.f("cam.look_height")), 0), m_camera.eye);
    // T027 结算相机：骑手下车时把相机平滑拉到车的右后方，同时看清骑手和掀开的箱子
    if (m_settleCamBlend > 1e-4f) {
        const float b = m_settleCamBlend * m_settleCamBlend * (3.0f - 2.0f * m_settleCamBlend);
        const double h = s.heading;
        const glm::vec3 fwd(-std::sin(h), 0.0f, -std::cos(h));     // 车头方向 (-z)
        const glm::vec3 left(-std::cos(h), 0.0f, std::sin(h));
        const float cs = static_cast<float>(t.f("settle.cam_side"));
        const float cu = static_cast<float>(t.f("settle.cam_up"));
        const float cb = static_cast<float>(t.f("settle.cam_back"));
        const glm::vec3 boxW = carPos - fwd * static_cast<float>(t.f("ride.box_back")) +
                               left * 0.20f + glm::vec3(0.0f, static_cast<float>(t.f("ride.box_height")), 0.0f);
        // 从车尾绕到骑手对侧，避免肩背盖住握点。靠近时抬高机位，窄窗仍能看清人车。
        const float reveal = glm::smoothstep(.28f, .72f, m_settleProgress);
        glm::vec3 settleEye = carPos - fwd * (cb * (1.f - 1.40f * reveal)) - left * cs * (1.f - .44f * reveal)
                             + glm::vec3(0.0f, cu + 1.95f * reveal, 0.0f);
        settleEye = clipCamera(boxW, settleEye);  // 不穿进旁边楼房
        m_camera.fovYDeg = glm::mix(m_camera.fovYDeg, static_cast<float>(t.f("settle.cam_fov")), b);
        m_camera.eye = glm::mix(m_camera.eye, settleEye, b);
        m_camera.target = glm::mix(m_camera.target, boxW, b);
    }
    // 宽高比按左格算：用整个窗口的宽高比会把画面横向压扁
    m_frame.rideViewProj = m_camera.proj(r.aspect()) * m_camera.view();
    m_frame.viewProj = m_frame.rideViewProj;
    m_frame.eye = m_camera.eye;
    m_frame.rideEye = m_camera.eye;
    m_frame.fogDensity = static_cast<float>(t.f("fog.density"));

    // ---- 光照参数（所有着色器共用） ----
    const double az = glm::radians(t.f("light.azimuth")), el = glm::radians(t.f("light.elevation"));
    m_frame.lightDir = glm::vec3(static_cast<float>(std::cos(el) * std::cos(az)), static_cast<float>(std::sin(el)),
                                 static_cast<float>(-std::cos(el) * std::sin(az)));
    m_frame.shadowPass = false;
    m_frame.cullViewProj = m_frame.rideViewProj;
    adjustView(m_frame, r.aspect());  // T010：子类可以换相机（俯视调试视图）

    // T020：天空（参数变了先重烘天空盒和 IBL），然后才画阴影图和物体：天空在最远处，后画的都盖在它上面
    updateSkyAndIbl();
    drawSky();

    // T021：先站在太阳的位置画一遍深度（阴影图），主 pass 里每个像素拿自己去比
    m_frame.shadow.on = false;
    if (t.f("shadow.enabled") > 0.5) renderShadowMap(carPos, camFwd, s, alpha);

    glEnable(GL_DEPTH_TEST);  // 课上的 Z-buffer：每个像素只保留离相机最近的那个片元

    drawGround();
    drawWorld();
    drawPlayer(s, alpha);
    if (t.f("ibl.test_spheres") > 0.5) drawTestSpheres(carPos, camFwd);
    glDisable(GL_DEPTH_TEST);  // 交还给 ImGui（它自己也会设置，这里只是保持状态整洁）
}

void RideFlatScene::renderShadowMap(const glm::vec3& carPos, const glm::vec3& camFwd, const ride::Vehicle::State& s,
                                    double alpha) {
    const auto& t = core::Tuning::instance();
    // ---- 太阳的正交投影：中心在玩家前方，覆盖 ±radius（在太阳的视角里量） ----
    // 深度范围：地面上离中心 radius 的点，沿光线方向前后差 radius / tan(高度角)（太阳越低，地面越「斜」）；
    // 往太阳那边再多留 depth_extra（最高的楼顶），往背光那边留一点余量
    const float radius = static_cast<float>(t.f("shadow.radius"));
    const int size = static_cast<int>(std::lround(t.f("shadow.size")));
    const glm::vec3 center = carPos + camFwd * (static_cast<float>(t.f("shadow.ahead")) * radius);
    const float sinEl = std::max(m_frame.lightDir.y, 0.087f);  // 高度角至少按 5° 算
    const float spread = radius * std::sqrt(1.0f - sinEl * sinEl) / sinEl;
    const float extra = static_cast<float>(t.f("shadow.depth_extra"));
    const gfx::ShadowFrustum f = gfx::directionalShadow(m_frame.lightDir, center, radius, size, spread + extra, spread + 20.0f);
    if (!m_shadowMap.begin(size)) {
        m_post.rebind();
        return;
    }

    // ---- 阴影 pass：同一套 drawWorld / drawPlayer，只是相机换成太阳、剔除按太阳的视锥、片元着色器直接返回 ----
    // 地面块不画进阴影图：它们只接收影子（路缘 15 cm 的影子可以忽略），还顺带免掉了面积最大的一片自阴影条纹
    const ViewFrame saved = m_frame;
    m_frame.viewProj = f.viewProj;
    m_frame.cullViewProj = f.viewProj;
    m_frame.shadowPass = true;
    glEnable(GL_DEPTH_TEST);
    drawWorld();
    drawPlayer(s, alpha);
    m_frame = saved;

    // ---- 主 pass 用的参数 ----
    m_frame.shadow.on = true;
    m_frame.shadow.viewProj = f.viewProj;
    m_frame.shadow.texelWorld = f.texelWorld;
    m_frame.shadow.normalOffset = static_cast<float>(t.f("shadow.normal_offset"));
    m_frame.shadow.biasDepth = static_cast<float>(t.f("shadow.bias_cm") * 0.01) / f.depthRange;  // m → [0,1] 深度值
    m_frame.shadow.pcf = static_cast<float>(t.f("shadow.pcf"));
    m_post.rebind();  // 回到 HDR 画布（天空已经画好了，不清屏）
}

void RideFlatScene::drawPlayer(const ride::Vehicle::State& s, double alpha, const std::function<void()>& contents) {
    const bool onboard = static_cast<bool>(contents);
    const auto& t = core::Tuning::instance();
    const glm::vec3 carPos(s.pos);
    // ---- 骑手 + 电瓶车（T018：零件树）：每个零件的模型矩阵 = 车身变换（平移 · 航向 · 倾斜 · 俯仰）
    //      × 一路连乘下来的节点矩阵（bike → pelvis → thigh → shin → foot …）× 零件自己的平移 · 缩放 ----
    if (m_lambert.loaded()) {
        applyFrameUniforms(m_lambert);
        // T027：结算下车时视觉上把车身倾角平滑回正（停车状态，不改物理状态）
        ride::Vehicle::State drawS = s;
        if (m_settling) {
            const float upright = std::clamp(m_settleProgress / 0.16f, 0.0f, 1.0f);
            drawS.lean *= (1.0 - upright);
        }
        const glm::quat q(ride::Vehicle::orientationOf(drawS));
        const glm::mat4 body = glm::translate(glm::mat4(1.0f), carPos) * glm::mat4_cast(q);
        // 单脚撑地（T003b）：一侧的腿按关键帧伸出去点地再收回（伸 0.2 s、收 0.3 s），代替以前凭空出现的竖腿。
        // 伸出去的方向 = 世界竖直向下、往外偏 15°，换到车身坐标系（车是斜的，腿相对车身要多张开）
        const float footTime = static_cast<float>(t.f("ride.foot_time"));
        const float w = s.footTimer > 0 ? RiderRig::footWeight(footTime - static_cast<float>(s.footTimer), footTime) : 0.0f;
        const glm::vec3 legDir = RiderRig::legDirection(glm::mat3_cast(q), m_footSide, 15.0f);
        const double dist = lerp(m_wheelDistPrev, m_wheelDist, alpha);
        const float wheel = static_cast<float>(-std::fmod(dist / RiderRig::kWheelR, 2.0 * 3.14159265358979));
        // T027：结算动画期间用 poseSettle（真正下车走到车尾并抬手掀盖），否则用骑行姿势
        glm::vec3 pelvisOffset(0.0f);
        if (m_settling) {
            float lidOut = 0.0f;
            m_rig.poseSettle(m_settleProgress, m_rigEuler, pelvisOffset, lidOut);
        } else {
            m_rig.posePlayer(wheel, w, m_footSide, legDir, m_rigEuler);
        }
        glm::vec3 pal[kColCount];
        pal[kColFrame] = kFrame;
        pal[kColDark] = kDark;
        pal[kColWheel] = kWheel;
        pal[kColJacket] = kRider;
        pal[kColPants] = kPants;
        pal[kColSkin] = kSkin;
        pal[kColHelmet] = kRider;
        pal[kColBox] = kBoxColor;
        pal[kColTail] = {1.f, .08f, .035f};
        pal[kColTread] = {.27f,.275f,.29f};
        // T019 材质：车架是金属（高光带车架的颜色），头盔、箱子是光滑的塑料壳，其余（衣服、轮胎、皮肤）用默认的哑光
        const float rough = static_cast<float>(t.f("mat.rough"));
        const float frameRough = static_cast<float>(t.f("mat.frame_rough"));
        const float frameMetal = static_cast<float>(t.f("mat.frame_metal"));
        const float shellRough = static_cast<float>(t.f("mat.helmet_rough"));
        glm::mat4 jacket(1);
        Elbows elbows{};
        int armCount = 0;
        auto drawPart = [&](RigMesh mesh, const glm::mat4& model, int color) {
            if (mesh == RigMesh::Jacket) jacket = model;
            // 前臂原点就是逆运动学修正后的肘点。上臂从肩口直接放样到肘，不再叠画封闭袖管。
            if (mesh == RigMesh::Sleeve) return;
            if (mesh == RigMesh::Forearm) elbows[armCount++] = glm::vec3(model[3]);
            const bool frame = color == kColFrame, plastic = color == kColHelmet || color == kColBox;
            m_lambert.set("uMetallic", frame ? frameMetal : 0.0f);
            m_lambert.set("uModel", model);
            if (mesh >= RigMesh::Head) {
                m_playerMeshes.draw(mesh, m_lambert, pal[color], rough, shellRough);
                return;
            }
            m_lambert.set("uRoughness", frame ? frameRough : plastic ? shellRough : rough);
            m_lambert.set("uColor", pal[color]);
            (mesh == RigMesh::Cyl ? static_cast<const gfx::Mesh&>(m_cyl) : m_cube).draw();
        };
        const auto g = box::BoxScene::readGeometry();
        const float boxH = static_cast<float>(t.f("ride.box_height"));
        const float boxB = static_cast<float>(t.f("ride.box_back"));
        const glm::vec3 center(0, boxH, boxB);
        const auto base = glm::translate(body, center);
        if (onboard) {
            m_rig.emitBike(body, m_rigEuler, drawPart);
        } else if (m_settling) {
            RiderRig::Contact hands;
            hands.weight = glm::smoothstep(.53f, .65f, m_settleProgress);
            for (int i = 0; i < 2; ++i) hands.hand[i] = center + BoxShell::grip(g, m_lidAngleDeg, i == 1);
            m_rig.emitSettle(body, m_rigEuler, pelvisOffset, drawPart, &hands);
            m_eyeInBox = glm::vec3(glm::inverse(base) * glm::vec4(m_rig.eyePosition(), 1));
        } else {
            m_rig.emit(body, m_rigEuler, RiderRig::kPlayer, drawPart);
        }
        if (armCount == 2) {
            for (auto& elbow : elbows) elbow = glm::transpose(glm::mat3(jacket)) * (elbow - glm::vec3(jacket[3]));
            m_lambert.set("uMetallic",0.f);
            m_lambert.set("uModel",jacket);
            m_playerMeshes.drawSleeves(elbows,m_lambert,pal[kColJacket],rough);
        }
        m_boxWorld = base;
        m_boxShell.prepare(g);
        auto finish = [&](BoxShell::Part part, glm::vec3 color, float grain, float metal = 0.f) {
            m_lambert.set("uColor", color);
            m_lambert.set("uRoughness", grain);
            m_lambert.set("uMetallic", metal);
            m_boxShell.draw(part);
        };
        const glm::vec3 binding(.125f, .15f, .19f), silver(.78f, .80f, .82f);
        m_lambert.set("uModel", base);
        finish(BoxShell::Body, kBoxColor, shellRough);
        finish(BoxShell::Reflector, {.98f, .98f, .94f}, .28f);
        finish(BoxShell::Trim, binding, .64f);
        // 货架顶面 y = 0.745 m，底座填满箱底到货架之间的高度。
        const float support = boxH + g.floorY() - BoxShell::baseDepth - RiderRig::kRackTop;
        if (support > 0) {
            const auto pad = glm::translate(body, glm::vec3(0, RiderRig::kRackTop + .5f * support, boxB));
            m_lambert.set("uModel", glm::scale(pad, glm::vec3(std::min(.30f, g.innerWidth), support,
                                                             std::min(.40f, g.innerWidth))));
            m_cube.draw();
        }
        const bool interiorVisible = onboard || m_lidAngleDeg > 0.f;
        auto lining = [&](BoxShell::Part part, const glm::mat4& model) {
            if (!interiorVisible) return;
            if (!m_frame.shadowPass && m_shellFoil.loaded() && m_box.bindShellFoil(m_shellFoil)) {
                applyFrameUniforms(m_shellFoil);
                m_shellFoil.set("uModel", model);
                m_shellFoil.set("uNormalMat", model);
                m_boxShell.draw(part);
                m_lambert.use();
            } else {
                m_lambert.set("uModel", model);
                finish(part, silver, .42f, .48f);
            }
        };
        lining(BoxShell::Foil, base);
        if (onboard) {
            contents();  // 餐品先写入深度，右下窗的后壁和盖板最后混合。
            glEnable(GL_DEPTH_TEST);
            applyFrameUniforms(m_lambert);
        }
        // 先找出每个像素最近的表面，再只混合一次。防止外皮、铝膜、标志多层相叠遮住餐品。
        auto layer = [](float opacity, auto draw) {
            if (opacity <= 0.f) return;
            if (opacity >= 1.f) { draw(); return; }
            glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
            draw();
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            glDepthFunc(GL_EQUAL);
            glEnable(GL_BLEND);
            glBlendColor(0,0,0,opacity);
            glBlendFuncSeparate(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA, GL_ZERO, GL_ONE);
            draw();
            glDisable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthFunc(GL_LESS);
        };
        const float rear = onboard ? glm::mix(static_cast<float>(t.f("boxview.near_wall_alpha")), 1.f,
                                               glm::smoothstep(.3f, .65f, m_settleZoomT)) : 1.f;
        layer(rear, [&] {
            m_lambert.set("uModel", base);
            finish(BoxShell::RearBody, kBoxColor, shellRough);
            finish(BoxShell::RearReflector, {.98f, .98f, .94f}, .28f);
            finish(BoxShell::RearTrim, binding, .64f);
            lining(BoxShell::RearFoil, base);
        });
        const auto lid = base * BoxShell::lidTransform(g, m_lidAngleDeg);
        layer(onboard ? m_box.lidOpacity() : 1.f, [&] {
            m_lambert.set("uModel", lid);
            finish(BoxShell::Lid, kBoxColor, shellRough);
            finish(BoxShell::Pin, silver, .35f, .76f);
            finish(BoxShell::Seal, binding, .64f);
            lining(BoxShell::Liner, lid);
        });
        m_lambert.set("uMetallic", 0.f);
        m_lambert.set("uRoughness", rough);
    }
}

void RideFlatScene::applyFrameUniforms(gfx::Shader& sh) const {
    const auto& t = core::Tuning::instance();
    sh.use();
    sh.set("uViewProj", m_frame.viewProj);
    sh.set("uLightDir", m_frame.lightDir);
    // T019（D077）：tuning 里的颜色是 sRGB，解码成线性再乘亮度倍数；着色器里全是线性值
    const float sunI = static_cast<float>(t.f("light.sun_intensity"));
    const float ambI = static_cast<float>(t.f("light.ambient_intensity"));
    sh.set("uSunColor", gfx::srgbToLinear(toVec3(t.color("light.sun"))) * sunI);
    sh.set("uAmbientSky", gfx::srgbToLinear(toVec3(t.color("light.ambient_sky"))) * ambI);
    sh.set("uAmbientGround", gfx::srgbToLinear(toVec3(t.color("light.ambient_ground"))) * ambI);
    sh.set("uCamPos", m_frame.eye);
    // 雾色 = 地平线的天空色（和天空画法一样：解码后乘 sky.intensity），远处的物体才能和天空接上
    sh.set("uFogColor", gfx::srgbToLinear(toVec3(t.color("sky.horizon"))) * static_cast<float>(t.f("sky.intensity")));
    sh.set("uFogDensity", m_frame.fogDensity);
    // 默认材质（各处画特殊材质时自己改，画完改回来）和自发光亮度
    sh.set("uRoughness", static_cast<float>(t.f("mat.rough")));
    sh.set("uMetallic", 0.0f);
    sh.set("uEmissive", static_cast<float>(t.f("post.emissive")));
    // T021 阴影：主 pass 采样阴影图；阴影 pass 里片元着色器直接返回，阴影图也不能同时绑在采样单元上
    gfx::setShadowUniforms(sh, m_frame.shadow, m_frame.shadowPass);
    gfx::bindShadowTexture(m_frame.shadow.on && !m_frame.shadowPass ? m_shadowMap.texture() : 0);
    // T020 IBL：辐照度图、预滤波图、BRDF LUT（关着时绑占位纹理，着色器用回半球光）
    gfx::setIblUniforms(sh, m_iblU);
    gfx::bindIblTextures(m_iblU.on ? &m_ibl : nullptr);
}

void RideFlatScene::drawGroundPlane(float y) {
    // 地面：一块 2 km 的大平面，网格线在片元着色器里按世界坐标生成
    if (!m_ground.loaded()) return;
    const auto& t = core::Tuning::instance();
    applyFrameUniforms(m_ground);
    m_ground.set("uModel", glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, y, 0.0f)));
    m_ground.set("uColor", toVec3(t.color("ground.color")));
    m_ground.set("uLineColor", toVec3(t.color("ground.line")));
    m_plane.draw();
}

void RideFlatScene::drawPhonePanel(const ui::Rect& r, int windowHeight) {
    // 手机面板（占位）：ImGui 窗口钉在右上格。ImGui 原点在左上、单位是逻辑像素，要换算
    const ImGuiIO& io = ImGui::GetIO();
    const float sx = io.DisplayFramebufferScale.x > 0 ? io.DisplayFramebufferScale.x : 1.0f;
    const float sy = io.DisplayFramebufferScale.y > 0 ? io.DisplayFramebufferScale.y : 1.0f;
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(r.x) / sx, static_cast<float>(r.toTopLeftY(windowHeight)) / sy));
    ImGui::SetNextWindowSize(ImVec2(static_cast<float>(r.w) / sx, static_cast<float>(r.h) / sy));
    ImGui::SetNextWindowBgAlpha(1.0f);
    ImGuiWindowFlags flags = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse |
                                   ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                                   ImGuiWindowFlags_NoBringToFrontOnFocus;
    const bool app = usesPhoneApp();
    if (app) {
        flags |= ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                 ImGuiWindowFlags_NoNavInputs | ImGuiWindowFlags_NoNavFocus;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0,0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.f);
    }
    ImGui::Begin(phoneTitle(), nullptr, flags);
    drawPhoneContents();
    ImGui::End();
    if (app) ImGui::PopStyleVar(3);
}

void RideFlatScene::drawPhoneContents() {
    const auto& s = m_curr;
    ImGui::Text("车速  %.0f km/h", s.speed * 3.6);
    ImGui::Text("汤    %.0f%%", m_box.soupFraction() * 100.0);
    if (s.footTimer > 0) ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.2f, 1.0f), "撑地中 %.1f s", s.footTimer);
    ImGui::TextDisabled("订单：—（W5）");
    ImGui::TextDisabled("剩余时间：—（W5）");
    ImGui::TextDisabled("导航：—（W3）");
    ImGui::Separator();
    const glm::vec3 g = m_box.input().effectiveGravity();
    ImGui::Text("箱内等效重力");
    ImGui::Text("(%+.2f, %+.2f, %+.2f)", g.x, g.y, g.z);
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
    ImGui::Text("转向 %+.2f   倾角 %+.1f°   撑地 %d 次%s", s.steer, s.lean * kRadToDeg, s.footCount,
                s.footTimer > 0 ? "（撑地中）" : "");
    ImGui::Text("箱子加速度 (%+.2f, %+.2f, %+.2f) m/s²", b.linAccel.x, b.linAccel.y, b.linAccel.z);
    const glm::vec3 g = b.effectiveGravity();
    ImGui::Text("等效重力   (%+.2f, %+.2f, %+.2f) m/s²", g.x, g.y, g.z);
    ImGui::Text("复位次数 %d", m_restarts);
}

void RideFlatScene::rectToImGui(const ui::Rect& r, int windowHeight, float& x0, float& y0, float& x1, float& y1) {
    const ImGuiIO& io = ImGui::GetIO();
    const float sx = io.DisplayFramebufferScale.x > 0 ? io.DisplayFramebufferScale.x : 1.0f;
    const float sy = io.DisplayFramebufferScale.y > 0 ? io.DisplayFramebufferScale.y : 1.0f;
    x0 = static_cast<float>(r.x) / sx;
    y0 = static_cast<float>(r.toTopLeftY(windowHeight)) / sy;
    x1 = x0 + static_cast<float>(r.w) / sx;
    y1 = y0 + static_cast<float>(r.h) / sy;
}

void RideFlatScene::drawRideHud(const ui::Rect& r, int windowHeight, double alpha) {
    // 画在 ImGui 的背景绘制层上：在 3D 画面之上、所有 ImGui 窗口（手机面板、F1 调参）之下。
    // 这一层不参与模拟，回放的 CSV 不受影响
    float x0, y0, x1, y1;
    rectToImGui(r, windowHeight, x0, y0, x1, y1);
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    dl->PushClipRect(ImVec2(x0, y0), ImVec2(x1, y1), true);

    // ---- ① 四周泛红（D047）：和保温箱红框同一个预警开关、同样的渐入渐出 ----
    const auto& w = m_box.spillWarning();
    const double level = std::clamp(lerp(w.levelPrev(), w.level(), alpha), 0.0, 1.0);
    if (level > 0.003) {
        const float band = 0.10f * std::min(x1 - x0, y1 - y0);
        const ImU32 red = IM_COL32(235, 35, 25, static_cast<int>(170.0 * level));
        const ImU32 clear = IM_COL32(235, 35, 25, 0);
        // AddRectFilledMultiColor 的四个角：左上、右上、右下、左下。边上是红，往里渐变到透明
        dl->AddRectFilledMultiColor(ImVec2(x0, y0), ImVec2(x1, y0 + band), red, red, clear, clear);  // 上
        dl->AddRectFilledMultiColor(ImVec2(x0, y1 - band), ImVec2(x1, y1), clear, clear, red, red);  // 下
        dl->AddRectFilledMultiColor(ImVec2(x0, y0), ImVec2(x0 + band, y1), red, clear, clear, red);  // 左
        dl->AddRectFilledMultiColor(ImVec2(x1 - band, y0), ImVec2(x1, y1), clear, red, red, clear);  // 右
    }

    // ---- ② 左下角：车速 + 汤离碗沿的余量条 ----
    const float pad = 16.0f;
    ImFont* font = ImGui::GetFont();
    const float big = ImGui::GetFontSize() * 2.6f, small = ImGui::GetFontSize();
    char speed[16];
    std::snprintf(speed, sizeof(speed), "%.0f", std::abs(m_curr.speed) * 3.6);
    const ImVec2 sz = font->CalcTextSizeA(big, FLT_MAX, 0.0f, speed);
    const float barW = 14.0f, barH = big + small + 6.0f;
    // T026：箱子里没有汤了（一局的第 3 单）就不画余量条
    const bool soupBar = (m_box.items() & box::kFoodSoup) != 0;
    const float boxW = std::max(sz.x, small * 3.2f) + (soupBar ? small * 1.3f + barW + pad * 0.75f : 0.0f) + 2.0f * pad * 0.75f,
                boxH = barH + pad;
    const ImVec2 b0(x0 + pad, y1 - pad - boxH), b1(b0.x + boxW, b0.y + boxH);
    dl->AddRectFilled(b0, b1, IM_COL32(15, 18, 24, 150), 8.0f);
    const ImVec2 tp(b0.x + pad * 0.75f, b0.y + pad * 0.5f);
    dl->AddText(font, big, tp, IM_COL32(255, 255, 255, 235), speed);
    dl->AddText(font, small, ImVec2(tp.x, tp.y + big + 2.0f), IM_COL32(200, 205, 215, 220), "km/h");

    if (!soupBar) {
        dl->PopClipRect();
        return;
    }
    // 余量条：满格 = 本单开始时静止的余量；液面越接近碗沿越短。阈值处画一道刻度
    const double gapOn = box::BoxScene::readWarningParams().gapOn;
    const double full = m_restGap > 1e-6 ? m_restGap : std::max(gapOn * 2.0, 1e-3);
    const double frac = std::clamp(m_box.warningGap() / full, 0.0, 1.0);
    const double onFrac = std::clamp(gapOn / full, 0.0, 1.0);
    const float bx0 = b1.x - pad * 0.75f - barW, bx1 = bx0 + barW;
    const float by0 = b0.y + pad * 0.5f, by1 = by0 + barH;
    dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by1), IM_COL32(60, 64, 72, 200), 3.0f);
    ImU32 col = IM_COL32(80, 205, 110, 235);                                   // 绿：还早
    if (frac < onFrac * 1.6) col = IM_COL32(240, 200, 60, 240);                // 黄：快到阈值了
    if (w.active() || frac <= onFrac) col = IM_COL32(240, 55, 40, 250);        // 红：预警亮着
    const float fillTop = by1 - static_cast<float>(frac) * barH;
    if (frac > 0.0) dl->AddRectFilled(ImVec2(bx0, fillTop), ImVec2(bx1, by1), col, 3.0f);
    const float tick = by1 - static_cast<float>(onFrac) * barH;
    dl->AddLine(ImVec2(bx0 - 4.0f, tick), ImVec2(bx1 + 4.0f, tick), IM_COL32(255, 255, 255, 200), 2.0f);
    const char* label = "汤";
    const ImVec2 lsz = font->CalcTextSizeA(small, FLT_MAX, 0.0f, label);
    dl->AddText(font, small, ImVec2(bx0 - lsz.x - 4.0f, by0), IM_COL32(220, 225, 235, 220), label);

    dl->PopClipRect();
}

}  // namespace game
