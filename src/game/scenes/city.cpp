#include "game/scenes/city.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <glm/gtc/matrix_transform.hpp>

#include "core/metrics.h"
#include "core/tuning.h"
#include "gfx/frustum.h"

namespace game {
namespace {

glm::vec3 toVec3(const std::array<double, 3>& c) {
    return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}

// 地面各层的顶面高度 m。路面在 y = 0（车轮就在这里）；人行道和地块抬高一个马路牙子；
// 空地块再高一点，是一块草地。所有地面块的底都在 kSlabBottom。
//
// 深度冲突（z-fighting）：深度缓冲的精度随距离平方变差。透视投影下，距离 z 处能分辨的深度差约为
// z² / (near · 2^24)：near = 0.1 m 时，100 m 外约 6 mm，300 m 外约 5 cm，520 m 高的俯视相机约 16 cm。
// 两个面离得比这还近，谁在前就由舍入决定，画面上会一块块闪。所以这里的规则是：
//   ① 地面块在水平方向上互不重叠（路口、路段、人行道、地块正好拼满地图，单元测试检查），
//      不同高度的顶面只会相邻，不会上下叠在一起；
//   ② 兜底的大网格平面在路面下 5 cm，再用 glPolygonOffset 把它的深度往后推，远处也不会透上来；
//   ③ 俯视调试相机把近平面放远（见 adjustView）。
constexpr float kRoadTop = 0.0f;
constexpr float kCurbTop = 0.15f;
constexpr float kGrassTop = 0.22f;
constexpr float kSlabBottom = -0.3f;
constexpr float kFallbackPlaneY = -0.05f;

}  // namespace

void CityScene::Batch::add(const glm::vec3& center, const glm::vec3& size, const glm::vec3& color) {
    // 单位立方体（中心在原点、边长 1）→ 平移到 center、按 size 缩放。
    // 楼房和地面块都是轴对齐的，没有旋转；以后斜放的杂物在这里多乘一个旋转矩阵即可（D043）
    gfx::InstanceData d;
    d.model = glm::translate(glm::mat4(1.0f), center) * glm::scale(glm::mat4(1.0f), size);
    d.color = color;
    all.push_back(d);
    // 包围球：盒子中心为球心，半对角线为半径。比盒子大，所以剔除是保守的
    spheres.emplace_back(center, 0.5f * glm::length(size));
}

void CityScene::Batch::cull(const glm::mat4& viewProj, bool keepCulled) {
    const gfx::Frustum fr(viewProj);
    visible.clear();
    culled.clear();
    for (size_t i = 0; i < all.size(); ++i) {
        if (fr.sphereVisible(glm::vec3(spheres[i]), spheres[i].w)) visible.push_back(all[i]);
        else if (keepCulled) culled.push_back(all[i]);
    }
}

CityScene::CityScene(std::uint64_t seed) : m_seed(seed) {
    auto& t = core::Tuning::instance();
    const ride::CityParams d;
    t.def("city.block_m", d.blockM, 30.0, 120.0, "街区边长 m（两条路的路缘之间，含人行道）");
    t.def("city.major_w", d.majorW, 6.0, 30.0, "大路车行道宽 m（双向两车道，不含人行道）");
    t.def("city.minor_w", d.minorW, 3.0, 20.0, "小路车行道宽 m（不含人行道）");
    t.def("city.sidewalk_m", d.sidewalkM, 0.0, 10.0, "人行道宽 m（在街区里沿路缘一圈）");
    t.def("city.height_min", d.heightMin, 2.0, 100.0, "楼高下限 m");
    t.def("city.height_max", d.heightMax, 2.0, 200.0, "楼高上限 m（高度按 u^1.5 分布，矮楼多）");
    t.def("city.empty_lot", d.emptyLot, 0.0, 1.0, "地块空着的概率（留给以后的杂物）");
    t.def("city.setback_min", d.setbackMin, 0.0, 10.0, "楼房离地块边的最小缩进 m（四边各自随机）");
    t.def("city.setback_max", d.setbackMax, 0.0, 10.0, "楼房离地块边的最大缩进 m");
    t.def("city.corner_clear", d.cornerClear, 0.0, 12.0, "街区转角地块临街两边额外的缩进 m（路口拐弯空间，D045）");
    for (size_t i = 0; i < d.palette.size(); ++i) {
        const auto& c = d.palette[i];
        t.defColor("city.color_" + std::to_string(i + 1), {c.r, c.g, c.b}, "楼房配色（每栋楼从 6 种里挑一种，再加一点随机明暗）");
    }
    t.defColor("city.road_major", {0.22, 0.23, 0.26}, "大路路面颜色");
    t.defColor("city.road_minor", {0.42, 0.40, 0.38}, "小路路面颜色");
    t.defColor("city.sidewalk", {0.72, 0.70, 0.66}, "人行道颜色");
    t.defColor("city.ground", {0.60, 0.62, 0.55}, "地块（有楼的）地面颜色");
    t.defColor("city.lot_empty", {0.45, 0.62, 0.35}, "空地块（草地）颜色");
    t.def("city.debug_view", 0.0, 0.0, 1.0, "1 = 俯视调试视图（同 F2；只影响画面，不进回放）");
    t.def("city.debug_height", 520.0, 50.0, 1500.0, "俯视调试相机离地高度 m（相机在地图中心正上方）");
    // T012 路面事件（D050）。摆放用同一种子的另一条随机数流，改这些数不会改楼房
    t.def("city.road_events", 1.0, 0.0, 1.0, "1 = 有路面高低（减速带、坑洼、井盖、马路牙子）和悬挂；0 = 全部关掉，回到 T011 的平路（回归用）");
    game::defRoadTuning();
    game::defTrafficTuning();  // T015 红绿灯（D058）
    game::defCarTuning();      // T016 车流（D060）
    game::defClutterTuning();  // T017 占道杂物（D064–D066）
    regenerate(readCityParams());
}

void CityScene::rebuildTraffic(const ride::TrafficParams& p) {
    m_trafficParams = p;
    // 灯用同一种子的独立随机数流（stream 57），楼房、路面事件都不受影响
    m_lights = ride::TrafficLights::build(m_layout, p, m_seed);
    m_trafficStatic.clear();
    game::appendTrafficStatic(m_lights, m_trafficStatic);
    // 碰撞体 = 楼房 + 边界墙（T011）+ 灯杆。关掉红绿灯时没有灯杆，和 T014 之前逐位相同
    m_baseColliders = ride::cityColliders(m_layout);
    const auto poles = m_lights.poleColliders();
    m_baseColliders.insert(m_baseColliders.end(), poles.begin(), poles.end());
    updateColliders();
    std::fprintf(stderr, "[INFO] city 红绿灯：%zu 个路口有灯，%zu 根灯杆\n", m_lights.lights().size(),
                 m_lights.approaches().size());
}

void CityScene::updateColliders() {
    // T017：路边摊不动，和楼一样是静态碰撞体，排在最后。关掉杂物时没有路边摊，和 T016 逐位相同
    m_colliders = m_baseColliders;
    const auto stalls = m_clutter.stallColliders();
    m_colliders.insert(m_colliders.end(), stalls.begin(), stalls.end());
}

void CityScene::rebuildClutter(const ride::ClutterParams& p) {
    m_clutterParams = p;
    m_watchBody = -1;
    // 杂物用同一种子的独立随机数流（stream 59），城市、路面事件、灯、车都不受影响。
    // 路面事件的位置总是传进去（不管 city.road_events 开没开），所以开关路面事件不会改杂物的位置
    ride::ClutterLayout l = ride::generateClutter(m_layout, &m_road, p, m_seed, m_clutterSpots, m_layout.spawn);
    const auto& gc = l.groupCount;
    std::fprintf(stderr,
                 "[INFO] city 杂物：%zu 件会动 + %zu 个路边摊；放下 %d / 抽出 %d 组（单车排 %d、施工区 %d、路边摊 %d、垃圾点 %d、纸箱堆 %d）；避开 %zu 个点\n",
                 l.bodies.size(), l.stalls.size(), gc[0] + gc[1] + gc[2] + gc[3] + gc[4], l.groupsTried, gc[0], gc[1],
                 gc[2], gc[3], gc[4], m_clutterSpots.size());
    {
        // 按种类数件数（路边摊算在 stalls 里，不在 items 里）
        std::array<int, ride::kClutterKinds> kc{};
        for (const auto& it : l.items) ++kc[static_cast<int>(it.kind)];
        kc[static_cast<int>(ride::ClutterKind::Stall)] = static_cast<int>(l.stalls.size());
        std::string s;
        for (int k = 0; k < ride::kClutterKinds; ++k) {
            if (k) s += "、";
            s += ride::clutterKindName(static_cast<ride::ClutterKind>(k));
            s += " " + std::to_string(kc[k]);
        }
        std::fprintf(stderr, "[INFO] city 杂物按种类：%s\n", s.c_str());
    }
    m_clutter.build(std::move(l), p, m_layout.mapMin, m_layout.mapMax);
    m_clutterRenderer.setLayout(m_clutter.layout(), m_road);
    updateColliders();
}

void CityScene::setClutterSpots(std::vector<glm::dvec2> spots) {
    m_clutterSpots = std::move(spots);
    rebuildClutter(m_clutterParams);
}

void CityScene::rebuildCars(const ride::CarParams& p) {
    m_carParams = p;
    // 车道图 + 撒车：每辆车用同一种子的独立随机数流（stream 58 撒车，1000 + 编号 选路口），楼房、灯都不受影响。
    // 离玩家当前位置 playerClear 以内不撒车
    const auto& vs = vehicle().state();
    m_cars.build(m_layout, m_lights, p, m_seed, {vs.pos.x, vs.pos.z});
    m_movers.clear();
    m_carPrev.clear();
    std::fprintf(stderr, "[INFO] city 车流：%zu 辆车，%zu 段车道和路口连接\n", m_cars.cars().size(), m_cars.pieces().size());
}

CityScene::~CityScene() {
    if (m_statFrames > 0)
        std::fprintf(stderr, "[INFO] city 剔除统计：%lld 帧，平均每帧提交楼房 %.1f / %zu 栋\n", m_statFrames,
                     static_cast<double>(m_statSubmitted) / static_cast<double>(m_statFrames), m_buildings.all.size());
}

ride::CityParams CityScene::readCityParams() const {
    const auto& t = core::Tuning::instance();
    ride::CityParams p;
    p.blockM = t.f("city.block_m");
    p.majorW = t.f("city.major_w");
    p.minorW = t.f("city.minor_w");
    p.sidewalkM = t.f("city.sidewalk_m");
    p.heightMin = t.f("city.height_min");
    p.heightMax = std::max(p.heightMin, t.f("city.height_max"));
    p.emptyLot = t.f("city.empty_lot");
    p.setbackMin = t.f("city.setback_min");
    p.setbackMax = std::max(p.setbackMin, t.f("city.setback_max"));
    p.cornerClear = t.f("city.corner_clear");
    for (size_t i = 0; i < p.palette.size(); ++i) p.palette[i] = toVec3(t.color("city.color_" + std::to_string(i + 1)));
    return p;
}

ride::RoadParams CityScene::readRoadParams() const {
    ride::RoadParams p = game::readRoadTuning();
    p.curbTop = kCurbTop;  // 和画出来的地面一致
    p.grassTop = kGrassTop;
    return p;
}

void CityScene::rebuildRoad(const ride::RoadParams& p) {
    m_roadParams = p;
    m_road = ride::buildCityRoad(m_layout, p, m_seed);
    m_roadFx.clear();
    m_roadMarkers.clear();
    game::appendRoadFxInstances(m_road, m_roadFx);
    game::appendRoadFxMarkers(m_road, m_roadMarkers);
    // F015：马路牙子的斜坡画出来（颜色同它所属的那块地面）。和路面事件一起画，关掉 city.road_events 时也不画
    const auto& t = core::Tuning::instance();
    using K = ride::CityArea::Kind;
    for (const auto& a : m_layout.areas) {
        if (a.kind == K::Sidewalk) game::appendCurbRamps(ride::boundsOf(a.poly), p.curbTop, p.curbBevel, toVec3(t.color("city.sidewalk")), m_roadFx);
        else if (a.kind == K::Lot) game::appendCurbRamps(ride::boundsOf(a.poly), p.curbTop, p.curbBevel, toVec3(t.color("city.ground")), m_roadFx);
        else if (a.kind == K::LotEmpty) game::appendCurbRamps(ride::boundsOf(a.poly), p.grassTop, p.curbBevel, toVec3(t.color("city.lot_empty")), m_roadFx);
    }
    std::fprintf(stderr, "[INFO] city 路面：减速带 %zu 条，坑洼和井盖 %zu 个，台阶 %zu 块\n", m_road.bumps().size(),
                 m_road.dips().size(), m_road.steps().size());
    // T017：杂物要避开减速带、坑洼、井盖，画的时候还要读路面高度，所以路面变了杂物跟着重摆
    rebuildClutter(readClutterTuning());
}

const ride::RoadSurface* CityScene::road() const {
    return core::Tuning::instance().f("city.road_events") > 0.5 ? &m_road : nullptr;
}

void CityScene::regenerate(const ride::CityParams& p) {
    m_params = p;
    m_layout = ride::generateCity(p, m_seed);
    std::fprintf(stderr, "[INFO] city：种子 %llu，%zu 个路口，%zu 段路，%zu 栋楼，地图 %.0f × %.0f m，布局哈希 %016llx\n",
                 static_cast<unsigned long long>(m_seed), m_layout.points.size() - 1, m_layout.roads.size(),
                 m_layout.volumes.size(), m_layout.mapMax.x - m_layout.mapMin.x, m_layout.mapMax.y - m_layout.mapMin.y,
                 static_cast<unsigned long long>(m_layout.hash()));

    // ---- 数据层（点线面体）→ 渲染层（实例矩阵）。颜色每次生成时从 tuning 取 ----
    const auto& t = core::Tuning::instance();
    m_ground.clear();
    m_buildings.clear();
    using K = ride::CityArea::Kind;
    for (const auto& a : m_layout.areas) {
        float top = 0;
        glm::vec3 color;
        switch (a.kind) {
            case K::Junction:
            case K::RoadSegment:
                top = kRoadTop;
                color = toVec3(t.color(a.cls == ride::RoadClass::Major ? "city.road_major" : "city.road_minor"));
                break;
            case K::Sidewalk: top = kCurbTop; color = toVec3(t.color("city.sidewalk")); break;
            // 街区地面不画：地块正好铺满它，再画一遍就会上下重叠（见文件开头的深度冲突说明）
            case K::BlockGround: continue;
            case K::Lot: top = kCurbTop; color = toVec3(t.color("city.ground")); break;
            case K::LotEmpty: top = kGrassTop; color = toVec3(t.color("city.lot_empty")); break;
        }
        // 多边形现在都是矩形：按包围矩形拉伸成扁盒子（以后有非矩形时换成真正的拉伸网格）
        const ride::Rect2 r = ride::boundsOf(a.poly);
        const glm::dvec2 c = r.center(), s = r.size();
        m_ground.add({static_cast<float>(c.x), (top + kSlabBottom) * 0.5f, static_cast<float>(c.y)},
                     {static_cast<float>(s.x), top - kSlabBottom, static_cast<float>(s.y)}, color);
    }
    for (const auto& v : m_layout.volumes) {
        const ride::Rect2 r = ride::boundsOf(v.footprint);
        const glm::dvec2 c = r.center(), s = r.size();
        const auto h = static_cast<float>(v.height);
        m_buildings.add({static_cast<float>(c.x), h * 0.5f, static_cast<float>(c.y)},
                        {static_cast<float>(s.x), h, static_cast<float>(s.y)}, v.color);
    }
    // T011：碰撞体和画面读同一份「体」数据（D043）
    rebuildTraffic(readTrafficTuning());  // 碰撞体（楼房 + 边界墙 + 灯杆）在这里一起建
    rebuildCars(readCarTuning());         // T016：车道读灯的停止线，放在灯之后
    rebuildRoad(readRoadParams());  // T012：路面的台阶来自城市的「面」，城市变了路面也要重建
}

void CityScene::registerMetrics(core::Metrics& m) {
    RideFlatScene::registerMetrics(m);
    m_cityCols.seed = m.column("city.seed");
    m_cityCols.buildings = m.column("city.buildings");
    // T011 碰撞与推车（只在 city 里登记，旧场景的 CSV 列不变）
    m_cityCols.crash = m.column("ride.crash");            // 这一步撞车
    m_cityCols.scrape = m.column("ride.scrape");          // 这一步蹭墙
    m_cityCols.crashCount = m.column("ride.crash_count");
    m_cityCols.lock = m.column("ride.lock_s");            // 撞车锁定还剩几秒
    m_cityCols.walking = m.column("ride.walking");        // 推车模式
    m_cityCols.pushSpeed = m.column("ride.push_speed");   // 推车速度 m/s（负 = 后退）
    m_cityCols.pen = m.column("city.max_pen_cm");         // 推出后剩余的穿透 cm（应为 0）
    m_roadCols.registerCols(m);                           // T012 悬挂和路面
    m_trafficCols.registerCols(m);                        // T015 红绿灯
    m_carCols.registerCols(m);                            // T016 车流
    m_clutterCols.registerCols(m);                        // T017 占道杂物
}

void CityScene::fixedUpdate(const core::InputState& input, double dt) {
    // 调参面板改了城市参数 → 重新生成（同一种子，所以只有改动的那部分不同）
    const ride::CityParams p = readCityParams();
    if (!(p == m_params)) regenerate(p);
    const ride::RoadParams rp = readRoadParams();
    if (!(rp == m_roadParams)) rebuildRoad(rp);
    const ride::TrafficParams tp = readTrafficTuning();
    if (!(tp == m_trafficParams)) {
        rebuildTraffic(tp);
        rebuildCars(readCarTuning());  // 车道的停止线读灯，灯变了车流也要重建
    }
    const ride::CarParams cp = readCarTuning();
    if (!(cp == m_carParams)) rebuildCars(cp);
    const ride::ClutterParams clp = readClutterTuning();
    if (!(clp == m_clutterParams)) rebuildClutter(clp);
    // T017：R 重来时杂物也回原位（默认假设 8；基类在 RideFlatScene::fixedUpdate 里把车放回起点）
    if (input.wasPressed(core::Key::Restart)) resetClutter();
    const glm::dvec3 p0 = vehicle().state().pos;

    // T016（D061）：每个物理步「车先走、玩家后走」。
    //   ① 车流按玩家上一步结束时的样子推进一步，灯色读这一步结束时的时刻
    //   ② 玩家推进一步，碰撞检查用车走完以后的位置和速度（movers()）
    //   ③ 被撞到的车停 hitStopS 秒
    if (!m_cars.cars().empty()) {
        const auto& vs = vehicle().state();
        const glm::dvec2 fwd(-std::sin(vs.heading), -std::cos(vs.heading));
        ride::PlayerView pv;
        pv.box = ride::Vehicle::bodyObb(vs);
        pv.vel = fwd * (vs.speed + vs.pushSpeed) + vs.slideVel;
        m_carPrev.clear();
        for (const ride::Car& c : m_cars.cars()) m_carPrev.push_back(carPose(m_cars, c));
        m_cars.step(dt, static_cast<double>(m_steps + 1) * dt, m_lights, pv);
        m_cars.movers(m_movers);
    }
    // T017（计划 §2）：车流之后、玩家之前，杂物走一步——摩擦滑行、被车推、互相撞、撞楼和摊子。
    // 玩家撞杂物在 Vehicle::step 里算（dynBodies()），推出和 Δv 都在箱子读 BoxInput 之前
    if (!m_clutter.bodies().empty()) m_clutter.step(dt, m_colliders, m_movers.empty() ? nullptr : &m_movers);
    RideFlatScene::fixedUpdate(input, dt);
    if (vehicle().state().hitMover >= 0) m_cars.onHit(vehicle().state().hitMover);
    // T017：刚撞上杂物时打一行日志（被撞那件的速度、角速度；自测和写回放时对照用）
    if (const int id = vehicle().state().hitBody; id >= 0 && static_cast<size_t>(id) < m_clutter.bodies().size()) {
        const auto& vs = vehicle().state();
        const ride::Body2& b = m_clutter.bodies()[static_cast<size_t>(id)];
        std::fprintf(stderr, "[INFO] 第 %lld 步%s杂物 #%d（%s %.1f kg）：玩家 |Δv| %.2f m/s；它被撞出 %.2f m/s、角速度 %+.2f rad/s\n",
                     m_steps + 1, vs.clutterHitEvent == 2 ? "撞上" : "碰到", id,
                     ride::clutterKindName(m_clutter.layout().items[static_cast<size_t>(id)].kind), 1.0 / b.invMass,
                     vs.clutterDv, glm::length(b.vel), b.omega);
        m_watchBody = id;
        m_watchPos = b.pos;
        m_watchYaw = b.yaw;
        m_watchV = glm::length(b.vel);
    } else if (m_watchBody >= 0 && static_cast<size_t>(m_watchBody) < m_clutter.bodies().size() &&
               !m_clutter.bodies()[static_cast<size_t>(m_watchBody)].awake) {
        const ride::Body2& b = m_clutter.bodies()[static_cast<size_t>(m_watchBody)];
        std::fprintf(stderr, "[INFO] 第 %lld 步杂物 #%d 停下：从被撞的地方滑了 %.2f m（只按摩擦算 v²/2a = %.2f m），转了 %+.0f°\n",
                     m_steps + 1, m_watchBody, glm::length(b.pos - m_watchPos), m_watchV * m_watchV / (2.0 * b.slideDecel),
                     (b.yaw - m_watchYaw) * 57.29577951308232);
        m_watchBody = -1;
    }
    // T015：灯的时钟 = 物理步数 × dt（整数计步，不累加浮点）。闯红灯按这一步走完以后的时刻判
    ++m_steps;
    m_simTime = static_cast<double>(m_steps) * dt;
    const glm::dvec3 p1 = vehicle().state().pos;
    m_redRun.step(m_lights, {p0.x, p0.z}, {p1.x, p1.z}, m_simTime);
}

void CityScene::writeMetrics(core::Metrics& m) const {
    RideFlatScene::writeMetrics(m);
    m.set(m_cityCols.seed, static_cast<double>(m_seed));
    m.set(m_cityCols.buildings, static_cast<double>(m_layout.volumes.size()));
    const auto& s = vehicle().state();
    m.set(m_cityCols.crash, s.contactEvent == 2 ? 1.0 : 0.0);
    m.set(m_cityCols.scrape, s.contactEvent == 1 ? 1.0 : 0.0);
    m.set(m_cityCols.crashCount, s.crashCount);
    m.set(m_cityCols.lock, s.crashTimer);
    m.set(m_cityCols.walking, s.walking ? 1.0 : 0.0);
    m.set(m_cityCols.pushSpeed, s.pushSpeed);
    m.set(m_cityCols.pen, s.residualPen * 100.0);
    m_roadCols.write(m, s, boxScene());
    m_trafficCols.write(m, m_lights, m_redRun, m_simTime, s);
    m_carCols.write(m, m_cars, s);
    m_clutterCols.write(m, m_clutter, s);
}

glm::vec3 CityScene::clipCamera(const glm::vec3& from, const glm::vec3& eye) const {
    // 从车上的一点到相机连一条线段，和每栋楼的盒子（底面 × 高度）求交，取最先碰到的那栋。
    // 被挡住就把相机放到碰撞点前面 kGap（往车的方向退），画面就不会卡在楼里面
    constexpr double kGap = 0.3;
    const glm::dvec3 p0(from), p1(eye);
    const double len = glm::length(p1 - p0);
    if (len < 1e-6) return eye;
    double tMin = 1.0;
    for (const auto& v : m_layout.volumes) {
        const ride::Rect2 r = ride::boundsOf(v.footprint);
        double t = 0;
        if (ride::segmentVsBox(p0, p1, {r.min.x, -1.0, r.min.y}, {r.max.x, v.height, r.max.y}, t)) tMin = std::min(tMin, t);
    }
    if (tMin >= 1.0) return eye;
    const double t = std::max(0.0, tMin - kGap / len);
    return glm::vec3(p0 + (p1 - p0) * t);
}

void CityScene::drawPhoneContents() {
    // T011：撞车和推车的状态放在手机面板最上面，玩家一眼就知道为什么动不了
    const auto& s = vehicle().state();
    if (s.crashTimer > 0)
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "撞车！%.1f 秒后可以起步", s.crashTimer);
    else if (s.walking)
        ImGui::TextColored(ImVec4(0.4f, 0.85f, 1.0f, 1.0f), "推车中：S 后退  A/D 转车头  W 上车");
    RideFlatScene::drawPhoneContents();
}

bool CityScene::debugView() const {
    return m_debugToggle || core::Tuning::instance().f("city.debug_view") > 0.5;
}

void CityScene::render(const core::RenderContext& ctx, double alpha) {
    if (!m_cityGlTried) {
        m_cityGlTried = true;
        m_instShader.load("shaders/instanced.vert", "shaders/instanced.frag");
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        gfx::Mesh::cubeData(v, i);
        m_groundMesh.create(v, i);
        m_buildingMesh.create(v, i);
        m_culledMesh.create(v, i);
        m_roadFxMesh.create(v, i);
        m_trafficMesh.create(v, i);
        m_lampMesh.create(v, i);
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F2, false)) m_debugToggle = !m_debugToggle;
    m_alpha = alpha;  // T016：画车时插值用
    RideFlatScene::render(ctx, alpha);
}

void CityScene::adjustView(ViewFrame& f, float aspect) {
    if (!debugView()) return;
    // 俯视调试相机：在地图中心的正上方往下看，整座城都在画面里，屏幕上方是 -Z（出生时的车头方向）。
    // 只换「画面用的」矩阵，f.rideViewProj 不动，所以剔除结果和骑行视角完全一样
    const auto& t = core::Tuning::instance();
    const glm::dvec2 c = (m_layout.mapMin + m_layout.mapMax) * 0.5;
    const glm::vec3 center(static_cast<float>(c.x), 0.0f, static_cast<float>(c.y));
    gfx::Camera top;
    top.eye = center + glm::vec3(0.0f, static_cast<float>(t.f("city.debug_height")), 0.0f);
    top.target = center;
    top.up = glm::vec3(0.0f, 0.0f, -1.0f);  // 正下方看时 up 不能是 +Y（和视线平行，lookAt 会退化）
    top.fovYDeg = 60.0f;
    // 近平面放到相机高度的一半（最高的楼也离相机几百米）：深度精度 ∝ near，比默认的 0.1 m 好上千倍
    top.nearZ = top.eye.y * 0.5f;
    top.farZ = top.eye.y + 50.0f;
    f.viewProj = top.proj(aspect) * top.view();
    f.eye = top.eye;
    f.fogDensity = 0.0f;  // 几百米高往下看，雾会把整座城盖住
}

void CityScene::drawGround() {
    // 兜底平面的深度往后推：偏移 = factor × 斜率 + units × 最小可分辨深度差，所以斜着看、离得远时推得更多
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(4.0f, 16.0f);
    drawGroundPlane(kFallbackPlaneY);
    glDisable(GL_POLYGON_OFFSET_FILL);
    if (!m_instShader.loaded()) return;
    m_ground.cull(viewFrame().rideViewProj, false);
    m_groundMesh.setInstances(m_ground.visible);
    applyFrameUniforms(m_instShader);
    m_instShader.set("uOverrideAlpha", 0.0f);
    m_groundMesh.draw();
}

void CityScene::drawWorld() {
    if (!m_instShader.loaded()) return;
    const bool dbg = debugView();
    m_buildings.cull(viewFrame().rideViewProj, dbg);
    m_buildingMesh.setInstances(m_buildings.visible);
    applyFrameUniforms(m_instShader);
    m_instShader.set("uOverrideAlpha", 0.0f);
    const long long before = m_buildingMesh.drawCalls();
    m_buildingMesh.draw();  // 所有看得见的楼房：一次 draw call
    m_buildingDrawsLastFrame = m_buildingMesh.drawCalls() - before;
    ++m_statFrames;
    m_statSubmitted += static_cast<long long>(m_buildings.visible.size());

    // T012 路面事件：总共几百个实例，不做剔除，一次 draw call。关掉 city.road_events 时不画
    const bool events = road() != nullptr;
    if (events) {
        m_roadFxMesh.setInstances(m_roadFx);
        m_roadFxMesh.draw();
    }

    // T015 红绿灯：灯杆、灯箱、停止线（每根灯杆 10 个盒子，几百个实例，和路面事件一样不剔除，一次 draw call）；
    // 亮着的灯格每帧按灯色重建，用 uUnlit 画（不算光照、不加雾，远处也看得清灯色）
    if (!m_lights.empty()) {
        m_trafficMesh.setInstances(m_trafficStatic);
        m_trafficMesh.draw();
        m_trafficLamps.clear();
        game::appendTrafficLamps(m_lights, m_simTime, m_trafficLamps);
        if (dbg) game::appendTrafficMarkers(m_lights, m_simTime, m_trafficLamps);  // 俯视图里的路口柱子
        m_lampMesh.setInstances(m_trafficLamps);
        m_instShader.set("uUnlit", 1.0f);
        m_lampMesh.draw();
        m_instShader.set("uUnlit", 0.0f);
    }

    // T016 车流：dream car 的三份网格 + 尾灯，每份一次实例化 draw call；包围球视锥剔除（按骑行相机）
    if (!m_cars.cars().empty()) {
        m_carRenderer.draw(m_instShader, m_cars, m_carPrev, m_alpha, viewFrame().rideViewProj);
    }

    // T017 占道杂物：部件只有立方体、圆柱、圆锥台三种形状，每种一次实例化 draw call；
    // 150 m 距离剔除 + 包围球视锥剔除（按骑行相机）。俯视图里不剔除，每组再画一块彩色标记
    if (!m_clutter.bodies().empty() || !m_clutter.layout().stalls.empty()) {
        const auto& rs = rideState();
        m_clutterRenderer.draw(m_instShader, m_clutter, m_road, m_alpha, viewFrame().rideViewProj, {rs.pos.x, rs.pos.z},
                               core::Tuning::instance().f("clutter.draw_dist"), dbg);
    }

    // 调试视图：被剔除的楼房画成半透明红色（只混合、不写深度，不挡住后面的东西）
    if (dbg && !m_buildings.culled.empty()) {
        m_culledMesh.setInstances(m_buildings.culled);
        m_instShader.set("uOverrideColor", glm::vec3(0.95f, 0.15f, 0.12f));
        m_instShader.set("uOverrideAlpha", 0.35f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        m_culledMesh.draw();
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        m_instShader.set("uOverrideAlpha", 0.0f);
    }
    // 调试视图：车在几百米高处只有几个像素，在车的位置立一根醒目的标记柱（8 × 8 m，品红色）
    if (dbg) {
        const glm::vec3 car(rideState().pos);
        gfx::InstanceData marker;
        marker.model = glm::translate(glm::mat4(1.0f), car + glm::vec3(0.0f, 1.0f, 0.0f)) *
                       glm::scale(glm::mat4(1.0f), glm::vec3(8.0f, 2.0f, 8.0f));
        marker.color = glm::vec3(1.0f, 0.1f, 0.9f);
        m_culledMesh.setInstances({marker});
        m_culledMesh.draw();
        // T012：路面事件的标记柱（黄 = 减速带，黑 = 坑洼，青 = 井盖）
        if (events) {
            m_roadFxMesh.setInstances(m_roadMarkers);
            m_roadFxMesh.draw();
        }
    }
}

void CityScene::debugUI() {
    RideFlatScene::debugUI();
    ImGui::SeparatorText("city");
    ImGui::Text("种子 %llu   路口 %zu   路段 %zu   楼房 %zu", static_cast<unsigned long long>(m_seed),
                m_layout.points.size() - 1, m_layout.roads.size(), m_layout.volumes.size());
    ImGui::Text("视锥剔除：楼房 提交 %zu / 总数 %zu   地面块 %zu / %zu", m_buildings.visible.size(),
                m_buildings.all.size(), m_ground.visible.size(), m_ground.all.size());
    ImGui::Text("楼房 draw call：%lld 次/帧", m_buildingDrawsLastFrame);
    ImGui::Text("F2 俯视调试视图：%s（红色 = 被剔除）", debugView() ? "开" : "关");
    const auto& vs = vehicle().state();
    ImGui::Text("碰撞：撞车 %d 次  蹭墙 %d 次  锁定 %.1f s%s", vs.crashCount, vs.scrapeCount, vs.crashTimer,
                vs.walking ? "  推车中" : "");
    // T015
    static const char* kColorName[3] = {"绿", "黄", "红"};
    ImGui::Text("红绿灯：%zu 个路口  %zu 根灯杆  闯红灯 %d 次  时钟 %.1f s", m_lights.lights().size(),
                m_lights.approaches().size(), m_redRun.count(), m_simTime);
    const auto h = m_lights.ahead({vs.pos.x, vs.pos.z}, {-std::sin(vs.heading), -std::cos(vs.heading)}, 120.0);
    if (h.approach >= 0) {
        const auto ph = m_lights.phase(h.approach, m_simTime);
        ImGui::Text("前方 %.0f m：%s灯，还剩 %.1f s", h.dist, kColorName[static_cast<int>(ph.color)], ph.remain);
    } else {
        ImGui::Text("前方 120 m 内没有红绿灯");
    }
    // T016
    int stopped = 0;
    for (const ride::Car& c : m_cars.cars()) stopped += c.v < 0.1 ? 1 : 0;
    ImGui::Text("车流：%zu 辆（停着 %d），画了 %d 辆，每辆 %zu 个三角形；和车相撞 %d 次  滑行 %.1f m/s", m_cars.cars().size(),
                stopped, m_carRenderer.lastVisible(), m_carRenderer.trianglesPerCar(), vs.carHitCount, glm::length(vs.slideVel));
    // T017
    const auto& cl = m_clutter.layout();
    const auto& gc = cl.groupCount;
    ImGui::Text("杂物：%zu 件 + 路边摊 %zu 个（单车排 %d  施工区 %d  路边摊 %d  垃圾点 %d  纸箱堆 %d）", m_clutter.bodies().size(),
                cl.stalls.size(), gc[0], gc[1], gc[2], gc[3], gc[4]);
    ImGui::Text("  在动 %d 件  离开原位 %d 件  穿墙 %.1f cm；画了 %d 件 / %d 个部件实例，%d 次 draw call", m_clutter.awakeCount(),
                m_clutter.movedCount(), m_clutter.maxPen() * 100.0, m_clutterRenderer.lastVisible(),
                m_clutterRenderer.lastInstances(), m_clutterRenderer.drawCallsPerFrame());
    static const char* kHit[3] = {"", "轻碰", "撞车"};
    ImGui::Text("  撞杂物 %d 次，最近一次 |Δv| %.2f m/s%s%s", vs.clutterHitCount, vs.clutterDv, vs.clutterHitEvent ? "  这一步：" : "",
                kHit[std::clamp(vs.clutterHitEvent, 0, 2)]);
}

}  // namespace game
