#include "game/traffic_fx.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "core/tuning.h"

namespace game {
namespace {

// 造型尺寸 m（只影响画面；灯杆截面和碰撞体一样大，来自 TrafficParams::poleSize）
constexpr float kPoleH = 5.6f;      // 灯杆高
constexpr float kArmY = 5.3f;       // 横臂中心高度
constexpr float kArmT = 0.15f;      // 横臂粗
constexpr float kLampGap = 0.08f;   // 灯格之间、灯格到灯箱边的间隔
constexpr float kHeadDepth = 0.35f; // 灯箱厚（沿行车方向）
constexpr float kLampT = 0.04f;     // 灯格厚
constexpr float kLineTop = 0.008f;  // 停止线的薄板高（和坑洼井盖同一个高度，远处不和路面深度冲突）
constexpr float kVisor = 0.25f;     // 灯箱两侧遮光板往前伸多远（亮格只凸出 0.06 m，侧面看被它挡住）

constexpr glm::vec3 kPoleColor(0.32f, 0.33f, 0.35f);
constexpr glm::vec3 kHeadColor(0.10f, 0.10f, 0.11f);
constexpr glm::vec3 kLineColor(0.92f, 0.92f, 0.90f);
// 灯格：暗着（受光照）和亮着（uUnlit，原样输出）
constexpr glm::vec3 kDark[3] = {{0.06f, 0.20f, 0.09f}, {0.24f, 0.19f, 0.04f}, {0.24f, 0.05f, 0.05f}};  // 绿 黄 红
constexpr glm::vec3 kLit[3] = {{0.20f, 1.00f, 0.40f}, {1.00f, 0.78f, 0.10f}, {1.00f, 0.16f, 0.10f}};

gfx::InstanceData box(const glm::vec3& center, const glm::vec3& size, const glm::vec3& color) {
    gfx::InstanceData d;
    d.model = glm::translate(glm::mat4(1.0f), center) * glm::scale(glm::mat4(1.0f), size);
    d.color = color;
    return d;
}

// 来车方向 n 是坐标轴方向，所以所有零件都是轴对齐的盒子：along = 沿 n 的尺寸，lat = 横向尺寸
glm::vec3 sizeOf(const ride::Approach& a, float along, float height, float lat) {
    return a.axis == ride::LightAxis::X ? glm::vec3(along, height, lat) : glm::vec3(lat, height, along);
}
glm::vec3 v3(const glm::dvec2& p, float y) { return {static_cast<float>(p.x), y, static_cast<float>(p.y)}; }

float lampSize() { return static_cast<float>(core::Tuning::instance().f("traffic.lamp_m")); }
float headHeight(float lamp) { return 3.0f * lamp + 4.0f * kLampGap; }
float headCenterY(float lamp) { return kArmY - 0.5f * kArmT - 0.5f * headHeight(lamp); }
// 第 k 格（0 绿 1 黄 2 红；红在最上面）的中心高度
float lampY(float lamp, int k) { return headCenterY(lamp) + static_cast<float>(k - 1) * (lamp + kLampGap); }

}  // namespace

void defTrafficTuning() {
    auto& t = core::Tuning::instance();
    const ride::TrafficParams p;
    t.def("city.traffic_lights", 1.0, 0.0, 1.0, "1 = 有红绿灯（T015）；0 = 一盏都没有，灯杆的碰撞也没有（回归用）");
    t.def("traffic.green", p.green, 3.0, 60.0, "绿灯时长 s（design：20）");
    t.def("traffic.yellow", p.yellow, 1.0, 10.0, "黄灯时长 s（design：3）。红灯 = 横向的绿 + 黄（D058）");
    t.def("traffic.light_prob", p.lightProb, 0.0, 1.0, "大路 × 小路的路口有灯的概率（D058 选 A；大路 × 大路一定有，小路 × 小路没有）");
    t.def("traffic.stop_line_m", p.stopLineM, 0.0, 6.0, "停止线中心离路口方块边多远 m");
    t.def("traffic.pole_inset", p.poleInset, 0.2, 2.5, "灯杆离两条路缘各多远 m（往人行道里缩）");
    t.def("traffic.lamp_m", 0.45, 0.2, 1.2, "灯格边长 m（只影响画面；越大远处越容易看清灯色）");
}

ride::TrafficParams readTrafficTuning() {
    const auto& t = core::Tuning::instance();
    ride::TrafficParams p;
    p.enabled = t.f("city.traffic_lights") > 0.5;
    p.green = t.f("traffic.green");
    p.yellow = t.f("traffic.yellow");
    p.lightProb = t.f("traffic.light_prob");
    p.stopLineM = t.f("traffic.stop_line_m");
    p.poleInset = t.f("traffic.pole_inset");
    return p;
}

void appendTrafficStatic(const ride::TrafficLights& lights, std::vector<gfx::InstanceData>& out) {
    const auto& P = lights.params();
    const float lamp = lampSize();
    const float pole = static_cast<float>(P.poleSize);
    for (const ride::Approach& a : lights.approaches()) {
        const glm::dvec2 r = a.right();
        // 灯杆
        out.push_back(box(v3(a.pole, 0.5f * kPoleH), glm::vec3(pole, kPoleH, pole), kPoleColor));
        // 横臂：从灯杆伸到灯箱上方（沿横向）
        const float armLen = static_cast<float>(glm::length(a.head - a.pole)) + pole;
        out.push_back(box(v3(0.5 * (a.pole + a.head), kArmY), sizeOf(a, kArmT, kArmT, armLen), kPoleColor));
        // 灯箱：挂在横臂下，正面朝来车（−n）
        out.push_back(box(v3(a.head, headCenterY(lamp)), sizeOf(a, kHeadDepth, headHeight(lamp), lamp + 2.0f * kLampGap), kHeadColor));
        // 三个暗着的灯格，贴在灯箱正面
        const glm::dvec2 face = a.head - a.n * (0.5 * kHeadDepth + 0.5 * kLampT);
        for (int k = 0; k < 3; ++k) out.push_back(box(v3(face, lampY(lamp, k)), sizeOf(a, kLampT, lamp, lamp), kDark[k]));
        // 两侧的遮光板（真灯的「帽檐」）：往前伸 kVisor，从侧面看过来时挡住灯格。
        // 不挡的话，横向那组灯的侧边也会露出一条绿或红，远处分不清是哪个方向的灯
        const glm::dvec2 visorC = a.head - a.n * (0.5 * kHeadDepth + 0.5 * kVisor);
        const double side = 0.5 * lamp + kLampGap;
        for (double s : {-1.0, 1.0})
            out.push_back(box(v3(visorC + r * (s * side), headCenterY(lamp)), sizeOf(a, kVisor, headHeight(lamp), 0.03f), kHeadColor));
        // 底板：相机比灯低，从下面斜着看能看到亮格的底面，两侧板挡不住，底下再封一块
        out.push_back(box(v3(visorC, headCenterY(lamp) - 0.5f * headHeight(lamp)),
                          sizeOf(a, kVisor, 0.03f, static_cast<float>(2.0 * side) + 0.03f), kHeadColor));
        // 停止线：只画来车那半边（右半边）车道
        const glm::dvec2 c = a.stop + r * (0.5 * a.halfW);
        out.push_back(box(v3(c, 0.5f * kLineTop), sizeOf(a, static_cast<float>(P.stopLineW), kLineTop, static_cast<float>(a.halfW)), kLineColor));
    }
}

void appendTrafficLamps(const ride::TrafficLights& lights, double t, std::vector<gfx::InstanceData>& out) {
    const float lamp = lampSize();
    for (size_t i = 0; i < lights.approaches().size(); ++i) {
        const ride::Approach& a = lights.approaches()[i];
        const int k = static_cast<int>(lights.phase(static_cast<int>(i), t).color);
        // 比暗格再往外凸一点，盖住同一位置的暗格（不和它深度冲突）
        const glm::dvec2 face = a.head - a.n * (0.5 * kHeadDepth + 1.5 * kLampT);
        out.push_back(box(v3(face, lampY(lamp, k)), sizeOf(a, kLampT, lamp, lamp), kLit[k]));
    }
}

void appendTrafficMarkers(const ride::TrafficLights& lights, double t, std::vector<gfx::InstanceData>& out) {
    const auto& P = lights.params();
    for (const auto& l : lights.lights()) {
        const int k = static_cast<int>(ride::phaseAt(P, l.phase, ride::LightAxis::X, t).color);
        out.push_back(box(v3(l.center, 4.0f), glm::vec3(4.0f, 8.0f, 4.0f), kLit[k]));
    }
}

void TrafficMetrics::registerCols(core::Metrics& m) {
    ahead = m.column("traffic.ahead");          // 前方最近的有灯路口编号（−1 = 120 m 内没有）
    color = m.column("traffic.color");          // 它对本方向的灯色：0 绿 1 黄 2 红（−1 = 没有）
    remain = m.column("traffic.remain_s");      // 这一色还剩几秒
    stopDist = m.column("traffic.stop_dist");   // 后轮着地点到停止线 m（沿行车方向）
    redRun = m.column("traffic.red_run");       // 这一步闯了红灯
    redRuns = m.column("traffic.red_runs");     // 累计闯红灯次数（R、Enter 不清零）
}

void TrafficMetrics::write(core::Metrics& m, const ride::TrafficLights& lights, const ride::RedRunDetector& det,
                           double t, const ride::Vehicle::State& s) const {
    const glm::dvec2 pos(s.pos.x, s.pos.z);
    const glm::dvec2 fwd(-std::sin(s.heading), -std::cos(s.heading));
    const auto h = lights.ahead(pos, fwd, 120.0);
    if (h.approach >= 0) {
        const auto ph = lights.phase(h.approach, t);
        m.set(ahead, static_cast<double>(lights.approaches()[static_cast<size_t>(h.approach)].light));
        m.set(color, static_cast<double>(static_cast<int>(ph.color)));
        m.set(remain, ph.remain);
        m.set(stopDist, h.dist);
    } else {
        m.set(ahead, -1.0);
        m.set(color, -1.0);
        m.set(remain, 0.0);
        m.set(stopDist, -1.0);
    }
    m.set(redRun, det.lastEvent() >= 0 ? 1.0 : 0.0);
    m.set(redRuns, static_cast<double>(det.count()));
}

}  // namespace game
