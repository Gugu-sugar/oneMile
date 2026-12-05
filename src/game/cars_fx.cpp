#include "game/cars_fx.h"

#include <algorithm>
#include <cmath>
#include <tuple>

#include <glm/gtc/matrix_transform.hpp>

#include "core/tuning.h"
#include "gfx/dreamcar/dream_car.h"
#include "gfx/frustum.h"
#include "gfx/lod.h"

namespace game {
namespace {

constexpr double kPi = 3.14159265358979323846;
// 车漆：饱和度适中的几种颜色（种子挑），第 1 种是原作业 dream car 的青色
constexpr glm::vec3 kPaint[8] = {{0.035f, 0.37f, 0.43f}, {0.70f, 0.12f, 0.10f}, {0.92f, 0.92f, 0.90f}, {0.12f, 0.13f, 0.15f},
                                 {0.85f, 0.62f, 0.12f}, {0.20f, 0.32f, 0.62f}, {0.55f, 0.57f, 0.60f}, {0.25f, 0.45f, 0.25f}};
constexpr glm::vec3 kGlass(0.055f, 0.10f, 0.14f);  // 原作业的车窗色
constexpr glm::vec3 kBlack(0.05f, 0.055f, 0.065f);
constexpr glm::vec3 kLampOn(1.0f, 0.12f, 0.08f);
constexpr glm::vec3 kLampOff(0.35f, 0.04f, 0.04f);
// F1 按档上色（swarm.lod_tint = 1）：近绿、远红（和骑手的近档、远档同色）
constexpr glm::vec3 kLodTint[2] = {{0.15f, 0.85f, 0.25f}, {0.90f, 0.15f, 0.12f}};

}  // namespace

void defCarTuning() {
    auto& t = core::Tuning::instance();
    const ride::CarParams p;
    t.def("cars.enabled", 1.0, 0.0, 1.0, "1 = 大路上有车流（T016）；0 = 一辆车都没有（回归用）");
    t.def("cars.count", p.count, 0.0, 120.0, "全城多少辆车（D060 ②）");
    t.def("cars.v_min_kmh", p.vMinKmh, 5.0, 60.0, "巡航车速下限 km/h（每辆车随机）");
    t.def("cars.v_max_kmh", p.vMaxKmh, 5.0, 60.0, "巡航车速上限 km/h");
    t.def("cars.lane_offset", p.laneOffset, 1.0, 5.0, "车的中线离道路中线 m（D060 ③；路缘一侧留给电瓶车）");
    t.def("cars.length_m", p.lengthM, 2.0, 8.0, "车的碰撞盒长 m（dream car 缩放 0.75 后车身约 4.5 m）");
    t.def("cars.width_m", p.widthM, 1.0, 3.0, "车的碰撞盒宽 m（车身约 1.97 m，后视镜不算）");
    t.def("cars.a_max", p.aMax, 0.3, 5.0, "IDM 最大加速度 m/s²");
    t.def("cars.b_comf", p.bComf, 0.5, 6.0, "IDM 舒适减速度 m/s²");
    t.def("cars.s0", p.s0, 0.5, 10.0, "IDM 最小间距 m（停下时和前车隔多远）");
    t.def("cars.time_gap", p.timeGap, 0.3, 3.0, "IDM 安全时距 s");
    t.def("cars.stop_gap", p.stopGap, 0.0, 5.0, "停在停止线前多远 m");
    t.def("cars.brake_max", p.brakeMax, 2.0, 12.0, "车的最大刹车 m/s²（D060 ⑥）：越小越容易撞上冲出来的玩家");
    t.def("cars.turn_lat", p.turnLat, 0.5, 6.0, "转弯时的横向加速度 m/s²（弯道限速 √(它 × 半径)）");
    t.def("cars.yellow_decel", p.yellowDecel, 1.0, 8.0, "黄灯：能用这个减速度停在线前就停，否则过 m/s²（D060 ⑤）");
    t.def("cars.react_s", p.reactS, 0.0, 2.0, "发现玩家挡路后多久才刹车 s（D060 ⑥）：越大越容易被撞");
    t.def("cars.hit_stop_s", p.hitStopS, 0.0, 10.0, "撞了玩家以后车停多久 s（D059）");
    t.def("cars.straight_prob", p.straightProb, 0.0, 1.0, "大路 × 大路的路口直行的概率，其余右转（D060 ④）");
    t.def("cars.mass", p.mass, 300.0, 5000.0, "汽车质量 kg（D059：决定玩家被撞得多狠）");
    t.def("cars.subdiv", 8.0, 4.0, 24.0, "dream car 曲面片的细分（只影响画面；原作业默认 24）");
    t.def("cars.subdiv_far", 4.0, 2.0, 24.0, "远档 dream car 的细分（T018 LOD，默认假设 10）：每块曲面片每边切 它 / 2 段（近档原作业规定至少 6 段）；轮胎、排气管的段数也减半");
    t.def("cars.lod_m", 60.0, 1.0, 500.0, "汽车 LOD：离骑行相机超过这个距离用远档 m（迟滞用 swarm.lod_hyst）");
}

ride::CarParams readCarTuning() {
    const auto& t = core::Tuning::instance();
    ride::CarParams p;
    p.enabled = t.f("cars.enabled") > 0.5;
    p.count = static_cast<int>(std::lround(t.f("cars.count")));
    p.vMinKmh = t.f("cars.v_min_kmh");
    p.vMaxKmh = std::max(p.vMinKmh, t.f("cars.v_max_kmh"));
    p.laneOffset = t.f("cars.lane_offset");
    p.lengthM = t.f("cars.length_m");
    p.widthM = t.f("cars.width_m");
    p.aMax = t.f("cars.a_max");
    p.bComf = t.f("cars.b_comf");
    p.s0 = t.f("cars.s0");
    p.timeGap = t.f("cars.time_gap");
    p.stopGap = t.f("cars.stop_gap");
    p.brakeMax = t.f("cars.brake_max");
    p.turnLat = t.f("cars.turn_lat");
    p.yellowDecel = t.f("cars.yellow_decel");
    p.reactS = t.f("cars.react_s");
    p.hitStopS = t.f("cars.hit_stop_s");
    p.straightProb = t.f("cars.straight_prob");
    p.mass = t.f("cars.mass");
    return p;
}

CarPose carPose(const ride::CarTraffic& cars, const ride::Car& c) {
    // 模型车头朝 −Z。绕 Y 转 ψ 把 (0, 0, −1) 转到 (−sin ψ, 0, −cos ψ)，要它等于车的朝向 d → ψ = atan2(−d.x, −d.z)
    const glm::dvec2 d = cars.carDir(c);
    return {cars.carPos(c), std::atan2(-d.x, -d.y)};
}

void CarRenderer::draw(gfx::Shader& sh, const ride::CarTraffic& cars, const std::vector<CarPose>& prev, double alpha,
                       const glm::mat4& cullViewProj, const glm::vec3& rideEye) {
    if (!m_tried) {
        m_tried = true;
        const int steps = static_cast<int>(std::lround(core::Tuning::instance().f("cars.subdiv")));
        const gfx::DreamCarModel model = gfx::buildDreamCar(steps, 0.75f);
        m_paint.create(model.paintV, model.paintI);
        m_glass.create(model.glassV, model.glassI);
        m_black.create(model.blackV, model.blackI);
        std::vector<gfx::Vertex> cv;
        std::vector<uint32_t> ci;
        gfx::Mesh::cubeData(cv, ci);
        m_lamp.create(cv, ci);
        m_lampCenter[0] = model.lampCenter[0];
        m_lampCenter[1] = model.lampCenter[1];
        m_lampSize = model.lampSize + glm::vec3(0.0f, 0.0f, 0.01f);  // 往后多凸 1 cm，盖过车尾的漆面
        m_triangles = model.triangles;
        const int stepsFar = static_cast<int>(std::lround(core::Tuning::instance().f("cars.subdiv_far")));
        const gfx::DreamCarModel far = gfx::buildDreamCar(stepsFar, 0.75f, true);
        m_paintFar.create(far.paintV, far.paintI);
        m_glassFar.create(far.glassV, far.glassI);
        m_blackFar.create(far.blackV, far.blackI);
        m_trianglesFar = far.triangles;
    }
    const auto& tu = core::Tuning::instance();
    const float lodEdge = static_cast<float>(tu.f("cars.lod_m")), hyst = static_cast<float>(tu.f("swarm.lod_hyst"));
    const bool tint = tu.f("swarm.lod_tint") > 0.5;
    m_paintF.clear();
    m_glassF.clear();
    m_blackF.clear();
    m_levelCount[0] = m_levelCount[1] = 0;
    m_lastSwitches = 0;
    const gfx::Frustum fr(cullViewProj);
    m_paintI.clear();
    m_glassI.clear();
    m_blackI.clear();
    m_lampOn.clear();
    m_lampOff.clear();
    const auto& cs = cars.cars();
    m_lod.resize(cs.size(), -1);  // 车的个数开局定好，不增不减；新来的按距离直接选
    for (size_t i = 0; i < cs.size(); ++i) {
        const ride::Car& c = cs[i];
        CarPose now = carPose(cars, c);
        if (i < prev.size()) {
            // 插值：位置线性；角度走短的那一边
            const CarPose& p = prev[i];
            double dy = now.yaw - p.yaw;
            while (dy > kPi) dy -= 2.0 * kPi;
            while (dy < -kPi) dy += 2.0 * kPi;
            now.pos = p.pos + (now.pos - p.pos) * alpha;
            now.yaw = p.yaw + dy * alpha;
        }
        const glm::vec3 center(static_cast<float>(now.pos.x), 0.0f, static_cast<float>(now.pos.y));
        // LOD：先选档（看不见的车也更新，转回来时迟滞照样起作用），再做视锥剔除
        const int lvl = gfx::pickLod(m_lod[i], glm::length(center + glm::vec3(0.0f, 0.7f, 0.0f) - rideEye), &lodEdge, 1, hyst);
        if (m_lod[i] >= 0 && m_lod[i] != lvl) ++m_lastSwitches;
        m_lod[i] = lvl;
        if (!fr.sphereVisible(center + glm::vec3(0.0f, 0.7f, 0.0f), 2.7f)) continue;
        ++m_levelCount[lvl];
        auto& paintI = lvl == 0 ? m_paintI : m_paintF;
        auto& glassI = lvl == 0 ? m_glassI : m_glassF;
        auto& blackI = lvl == 0 ? m_blackI : m_blackF;
        const auto shade = [&](const glm::vec3& col) { return tint ? col * 0.35f + kLodTint[lvl] * 0.65f : col; };
        const glm::mat4 M = glm::translate(glm::mat4(1.0f), center) *
                            glm::rotate(glm::mat4(1.0f), static_cast<float>(now.yaw), glm::vec3(0.0f, 1.0f, 0.0f));
        gfx::InstanceData d;
        d.model = M;
        d.color = shade(kPaint[static_cast<size_t>(c.color) % 8]);
        paintI.push_back(d);
        d.color = shade(kGlass);
        glassI.push_back(d);
        d.color = shade(kBlack);
        blackI.push_back(d);
        for (const glm::vec3& lc : m_lampCenter) {
            gfx::InstanceData L;
            L.model = M * glm::translate(glm::mat4(1.0f), lc) * glm::scale(glm::mat4(1.0f), m_lampSize);
            L.color = c.braking() ? kLampOn : kLampOff;
            (c.braking() ? m_lampOn : m_lampOff).push_back(L);
        }
    }
    m_lastVisible = static_cast<int>(m_paintI.size() + m_paintF.size());
    m_lastTris = static_cast<long long>(m_triangles * m_paintI.size() + m_trianglesFar * m_paintF.size());
    m_lastDraws = 0;
    sh.set("uTwoSided", 1.0f);
    // T019 材质：车漆和车窗比默认（哑光）光滑得多，太阳的高光在车身上是一小块亮斑；黑色件（轮胎、保险杠）用默认
    const float rough = static_cast<float>(tu.f("mat.rough"));
    const float paint = static_cast<float>(tu.f("mat.car_paint_rough"));
    const float glass = static_cast<float>(tu.f("mat.car_glass_rough"));
    for (auto [mesh, inst, r] : {std::tuple{&m_paint, &m_paintI, paint}, std::tuple{&m_glass, &m_glassI, glass},
                                 std::tuple{&m_black, &m_blackI, rough}, std::tuple{&m_paintFar, &m_paintF, paint},
                                 std::tuple{&m_glassFar, &m_glassF, glass}, std::tuple{&m_blackFar, &m_blackF, rough}}) {
        sh.set("uRoughness", r);
        mesh->setInstances(*inst);
        mesh->draw();  // 实例数为 0 时不发 draw call
        m_lastDraws += inst->empty() ? 0 : 1;
    }
    sh.set("uRoughness", rough);
    sh.set("uTwoSided", 0.0f);
    m_lamp.setInstances(m_lampOff);
    m_lamp.draw();
    if (!m_lampOn.empty()) {
        // 刹车灯：不算光照、不加雾（和 T015 的灯格一样）
        sh.set("uUnlit", 1.0f);
        m_lamp.setInstances(m_lampOn);
        m_lamp.draw();
        sh.set("uUnlit", 0.0f);
    }
}

void CarMetrics::registerCols(core::Metrics& m) {
    count = m.column("cars.count");        // 车数
    stopped = m.column("cars.stopped");    // 停着（< 0.1 m/s）的车数
    nearest = m.column("cars.nearest_m");  // 玩家车身中心到最近一辆车的碰撞盒的距离 m
    hits = m.column("cars.hits");          // 玩家和汽车相撞（交换了动量）的累计次数
    hash = m.column("cars.hash");          // 全体车位置、车速的哈希（低 32 位；确定性检查用）
    slide = m.column("ride.slide_speed");  // 玩家被撞后的滑行速度 m/s
    carHit = m.column("ride.car_hit");     // 这一步和汽车：0 无，1 轻碰，2 撞车
    hitId = m.column("cars.hit_id");       // 这一步撞上的车的编号（−1 = 没有）
}

void CarMetrics::write(core::Metrics& m, const ride::CarTraffic& cars, const ride::Vehicle::State& s) const {
    int stop = 0;
    double best = 1e9;
    const ride::Obb2 body = ride::Vehicle::bodyObb(s);
    for (const ride::Car& c : cars.cars()) {
        if (c.v < 0.1) ++stop;
        const ride::Obb2 b = cars.carObb(c);
        const glm::dvec2 rel = body.center - b.center;
        const double ex = std::max(0.0, std::abs(glm::dot(rel, b.u)) - b.halfU);
        const double ey = std::max(0.0, std::abs(glm::dot(rel, b.v)) - b.halfV);
        best = std::min(best, std::sqrt(ex * ex + ey * ey));
    }
    m.set(count, static_cast<double>(cars.cars().size()));
    m.set(stopped, static_cast<double>(stop));
    m.set(nearest, cars.cars().empty() ? -1.0 : best);
    m.set(hits, static_cast<double>(s.carHitCount));
    m.set(hash, static_cast<double>(cars.hash() & 0xffffffffULL));
    m.set(slide, glm::length(s.slideVel));
    m.set(carHit, static_cast<double>(s.carHitEvent));
    m.set(hitId, static_cast<double>(s.hitMover));
}

}  // namespace game
