#include "game/road_fx.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "core/tuning.h"

namespace game {
namespace {

constexpr glm::vec3 kBumpYellow(0.95f, 0.78f, 0.10f);
constexpr glm::vec3 kBumpBlack(0.12f, 0.12f, 0.13f);
constexpr glm::vec3 kPotholeColor(0.10f, 0.10f, 0.11f);
constexpr glm::vec3 kManholeColor(0.40f, 0.41f, 0.43f);
constexpr float kStripe = 0.5f;     // 减速带一段条纹的长度 m
constexpr float kDecalTop = 0.008f; // 坑洼、井盖的薄片顶面离路面多高 m（太低远处会和路面深度冲突）
constexpr double kRadToDeg = 57.29577951308232;

gfx::InstanceData box(const glm::vec3& center, float yawRad, const glm::vec3& size, const glm::vec3& color) {
    gfx::InstanceData d;
    d.model = glm::translate(glm::mat4(1.0f), center) * glm::rotate(glm::mat4(1.0f), yawRad, glm::vec3(0, 1, 0)) *
              glm::scale(glm::mat4(1.0f), size);
    d.color = color;
    return d;
}

}  // namespace

void appendRoadFxInstances(const ride::RoadSurface& road, std::vector<gfx::InstanceData>& out) {
    for (const auto& b : road.bumps()) {
        const glm::dvec2 ab = b.b - b.a;
        const double L = glm::length(ab);
        if (L < 1e-6) continue;
        // 立方体的本地 x 轴转到 a→b 方向：绕 y 转 yaw，(1,0,0) → (cos yaw, 0, −sin yaw)
        const float yaw = static_cast<float>(std::atan2(-ab.y, ab.x));
        const int n = std::max(1, static_cast<int>(std::lround(L / kStripe)));
        const double seg = L / n;
        for (int i = 0; i < n; ++i) {
            const glm::dvec2 c = b.a + ab * ((i + 0.5) / n);
            // 画成一个扁盒子，高度取实际高度的 0.6 倍（余弦剖面的平均高度约一半，看起来不会太突兀）
            const float h = static_cast<float>(b.height * 0.6);
            out.push_back(box({static_cast<float>(c.x), h * 0.5f, static_cast<float>(c.y)}, yaw,
                              {static_cast<float>(seg), h, static_cast<float>(b.width)}, (i % 2 == 0) ? kBumpYellow : kBumpBlack));
        }
    }
    for (const auto& d : road.dips()) {
        const bool pot = d.kind == ride::RoadDip::Kind::Pothole;
        // 两块正方形（一块转 45°）叠成八边形；边长取直径的 0.83 倍，八边形的面积和圆差不多
        const float side = static_cast<float>(2.0 * d.radius * 0.83);
        const glm::vec3 c(static_cast<float>(d.center.x), kDecalTop * 0.5f, static_cast<float>(d.center.y));
        const glm::vec3 col = pot ? kPotholeColor : kManholeColor;
        out.push_back(box(c, 0.0f, {side, kDecalTop, side}, col));
        out.push_back(box(c, static_cast<float>(45.0 / kRadToDeg), {side, kDecalTop, side}, col));
    }
}

void appendCurbRamps(const ride::Rect2& r, double top, double bevel, const glm::vec3& color,
                     std::vector<gfx::InstanceData>& out) {
    if (bevel <= 0 || top <= 0) return;
    // 一块斜板 = 单位立方体按三根基向量拉伸（模型矩阵的三列）：
    //   u：沿坡面往下（从台阶边沿指向外面、往下），长度 = 坡面长 L = √(bevel² + top²)
    //   n：坡面的法线（朝上朝外），长度 = 板厚 kThick
    //   w：沿台阶边，长度 = 边长；取 u × n，保证三根基向量是右手系（不翻转三角形的绕序）
    // 板的顶面正好是坡面：中心 = 坡面中点 − n·kThick/2
    constexpr double kThick = 0.02;
    const double L = std::sqrt(bevel * bevel + top * top);
    const glm::dvec2 c = r.center(), s = r.size();
    struct Side {
        glm::dvec2 dir, mid;  // 朝外的方向、这条边的中点
        double len;
    };
    const Side sides[] = {{{1, 0}, {r.max.x, c.y}, s.y}, {{-1, 0}, {r.min.x, c.y}, s.y},
                          {{0, 1}, {c.x, r.max.y}, s.x}, {{0, -1}, {c.x, r.min.y}, s.x}};
    for (const Side& sd : sides) {
        const glm::dvec3 u = glm::dvec3(sd.dir.x * bevel, -top, sd.dir.y * bevel) / L;
        const glm::dvec3 n = glm::dvec3(sd.dir.x * top, bevel, sd.dir.y * top) / L;
        const glm::dvec3 w = glm::normalize(glm::cross(u, n));
        const glm::dvec3 midTop(sd.mid.x + sd.dir.x * 0.5 * bevel, 0.5 * top, sd.mid.y + sd.dir.y * 0.5 * bevel);
        const glm::dvec3 center = midTop - n * (0.5 * kThick);
        gfx::InstanceData d;
        d.model = glm::mat4(glm::vec4(glm::vec3(u * L), 0.0f), glm::vec4(glm::vec3(n * kThick), 0.0f),
                            glm::vec4(glm::vec3(w * sd.len), 0.0f), glm::vec4(glm::vec3(center), 1.0f));
        d.color = color;
        out.push_back(d);
    }
}

void appendRoadFxMarkers(const ride::RoadSurface& road, std::vector<gfx::InstanceData>& out) {
    for (const auto& b : road.bumps()) {
        const glm::dvec2 c = (b.a + b.b) * 0.5;
        out.push_back(box({static_cast<float>(c.x), 3.0f, static_cast<float>(c.y)}, 0.0f, {3.0f, 6.0f, 3.0f}, kBumpYellow));
    }
    for (const auto& d : road.dips()) {
        const glm::vec3 col = d.kind == ride::RoadDip::Kind::Pothole ? glm::vec3(0.1f, 0.1f, 0.1f) : glm::vec3(0.2f, 0.9f, 1.0f);
        out.push_back(box({static_cast<float>(d.center.x), 2.0f, static_cast<float>(d.center.y)}, 0.0f, {2.0f, 4.0f, 2.0f}, col));
    }
}

void defRoadTuning() {
    auto& t = core::Tuning::instance();
    const ride::RoadParams r;
    t.def("city.bump_prob", r.bumpProb, 0.0, 1.0, "每段路放一条减速带的概率");
    t.def("city.bump_h", r.bumpH, 0.01, 0.15, "减速带高 m（T014：6 → 5.5 cm，人定，D057）");
    t.def("city.bump_w", r.bumpW, 0.1, 2.0, "减速带宽（沿行车方向）m");
    t.def("city.bump_dist_min", r.bumpDistMin, 3.0, 30.0, "减速带离路口最近 m（逼玩家在路口前减速）");
    t.def("city.bump_dist_max", r.bumpDistMax, 3.0, 30.0, "减速带离路口最远 m");
    t.def("city.bump_gap_min", r.bumpGapMin, 0.5, 5.0, "减速带缺口宽度下限 m（T014：每条至少一个缺口，大路每个方向一个；车宽约 0.3 m）");
    t.def("city.bump_gap_max", r.bumpGapMax, 0.5, 5.0, "减速带缺口宽度上限 m");
    t.def("city.bump_taper", r.bumpTaper, 0.0, 1.0, "减速带两端的横向斜坡长 m（T014：从缺口边上蹭过时不会突然一颠）");
    t.def("city.pothole_minor_max", r.potholeMinorMax, 0.0, 6.0, "每段小路最多几个坑洼");
    t.def("city.pothole_major_max", r.potholeMajorMax, 0.0, 6.0, "每段大路最多几个坑洼");
    t.def("city.pothole_r_min", r.potholeRMin, 0.1, 1.0, "坑洼半径下限 m");
    t.def("city.pothole_r_max", r.potholeRMax, 0.1, 1.0, "坑洼半径上限 m");
    t.def("city.pothole_depth_min", r.potholeDepthMin, 0.01, 0.2, "坑洼深度下限 m");
    t.def("city.pothole_depth_max", r.potholeDepthMax, 0.01, 0.2, "坑洼深度上限 m");
    t.def("city.manhole_prob", r.manholeProb, 0.0, 1.0, "每段大路放一个井盖的概率");
    t.def("city.manhole_r", r.manholeR, 0.2, 0.6, "井盖半径 m");
    t.def("city.manhole_depth", r.manholeDepth, 0.0, 0.05, "井盖下沉 m");
    t.def("city.fx_gap", r.gap, 0.5, 10.0, "路面事件彼此之间、离路口的最小间隔 m");
    t.def("city.curb_bevel", r.curbBevel, 0.0, 1.5, "马路牙子外圈斜坡的水平长度 m（T012 修订 1）：越长骑上人行道越缓，0 = 直上直下");
}

ride::RoadParams readRoadTuning() {
    const auto& t = core::Tuning::instance();
    ride::RoadParams p;
    p.bumpProb = t.f("city.bump_prob");
    p.bumpH = t.f("city.bump_h");
    p.bumpW = t.f("city.bump_w");
    p.bumpDistMin = t.f("city.bump_dist_min");
    p.bumpDistMax = std::max(p.bumpDistMin, t.f("city.bump_dist_max"));
    p.bumpGapMin = t.f("city.bump_gap_min");
    p.bumpGapMax = std::max(p.bumpGapMin, t.f("city.bump_gap_max"));
    p.bumpTaper = t.f("city.bump_taper");
    p.potholeMinorMax = static_cast<int>(std::lround(t.f("city.pothole_minor_max")));
    p.potholeMajorMax = static_cast<int>(std::lround(t.f("city.pothole_major_max")));
    p.potholeRMin = t.f("city.pothole_r_min");
    p.potholeRMax = std::max(p.potholeRMin, t.f("city.pothole_r_max"));
    p.potholeDepthMin = t.f("city.pothole_depth_min");
    p.potholeDepthMax = std::max(p.potholeDepthMin, t.f("city.pothole_depth_max"));
    p.manholeProb = t.f("city.manhole_prob");
    p.manholeR = t.f("city.manhole_r");
    p.manholeDepth = t.f("city.manhole_depth");
    p.gap = t.f("city.fx_gap");
    p.curbBevel = t.f("city.curb_bevel");
    return p;
}

void RoadMetrics::registerCols(core::Metrics& m) {
    heave = m.column("ride.heave_cm");    // 车身起伏（后端）cm
    pitch = m.column("ride.pitch_deg");   // 俯仰（车头抬起为正）
    suspF = m.column("ride.susp_f_cm");   // 悬挂压缩量 = 接触高度 − 车身这一端 cm（正 = 比静平衡压得更深）
    suspR = m.column("ride.susp_r_cm");
    airF = m.column("ride.air_f");        // 这一端轮子离地
    airR = m.column("ride.air_r");
    roadF = m.column("ride.road_f_cm");   // 前后轮的接触高度 cm
    roadR = m.column("ride.road_r_cm");
    shelf = m.column("ride.shelf_mm");    // 货架弹簧位移 mm
    shelfAcc = m.column("ride.shelf_acc");  // 货架给箱子额外的竖直加速度 m/s²
    feature = m.column("ride.feature");   // 压着什么：0 无 1 减速带 2 坑洼 3 井盖 4 台阶
    friesTop = m.column("fries.top_mm");  // 最高的薯条质心离盒底 mm
    friesSpread = m.column("fries.vy_spread");  // 各根薯条竖直速度的标准差 m/s（整盘一起跳时接近 0）
}

void RoadMetrics::write(core::Metrics& m, const ride::Vehicle::State& s, const box::BoxScene& box) const {
    m.set(heave, s.pos.y * 100.0);
    m.set(pitch, s.pitch * kRadToDeg);
    m.set(suspF, (s.roadF - s.suspYF) * 100.0);
    m.set(suspR, (s.roadR - s.suspYR) * 100.0);
    m.set(airF, s.airF ? 1.0 : 0.0);
    m.set(airR, s.airR ? 1.0 : 0.0);
    m.set(roadF, s.roadF * 100.0);
    m.set(roadR, s.roadR * 100.0);
    m.set(shelf, s.shelfU * 1000.0);
    m.set(shelfAcc, s.shelfAcc);
    m.set(feature, static_cast<double>(static_cast<int>(s.feature)));
    m.set(friesTop, box.fries().topAboveTrayFloor() * 1000.0);
    m.set(friesSpread, box.fries().verticalSpeedSpread());
}

}  // namespace game
