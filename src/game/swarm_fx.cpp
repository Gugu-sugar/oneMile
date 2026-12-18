#include "game/swarm_fx.h"
#include "game/character_mesh.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "core/tuning.h"
#include "gfx/frustum.h"
#include "gfx/lod.h"
#include "gfx/mesh.h"

namespace game {
namespace {

// 骑手的衣服 / 头盔、外卖箱：几种常见的颜色，不用任何真实平台的配色和标志（卡片默认假设 6）
constexpr glm::vec3 kJacket[6] = {{0.85f, 0.55f, 0.10f}, {0.15f, 0.45f, 0.80f}, {0.80f, 0.20f, 0.18f},
                                  {0.20f, 0.60f, 0.35f}, {0.55f, 0.55f, 0.60f}, {0.45f, 0.25f, 0.60f}};
constexpr glm::vec3 kBike(0.12f, 0.13f, 0.15f);
constexpr glm::vec3 kSkin(0.85f, 0.68f, 0.55f);
constexpr glm::vec3 kWheel(0.06f, 0.06f, 0.07f);
constexpr glm::vec3 kSpoke(0.42f, 0.44f, 0.48f);  // 辐条、车架的浅灰（黑轮子上看得出在转）
constexpr glm::vec3 kPants(0.20f, 0.21f, 0.25f);
// F1 按档上色（swarm.lod_tint = 1）：近绿、中黄、远红
constexpr glm::vec3 kLodTint[3] = {{0.15f, 0.85f, 0.25f}, {0.95f, 0.85f, 0.10f}, {0.90f, 0.15f, 0.12f}};
constexpr unsigned kLodMask[3] = {RiderRig::kNpc, RiderRig::kMid, RiderRig::kFar};

}  // namespace

void defSwarmTuning() {
    auto& t = core::Tuning::instance();
    const ride::SwarmParams p;
    t.def("swarm.enabled", 1.0, 0.0, 1.0, "1 = 绿灯路口会冲出闯红灯的骑手群（T018）；0 = 一个骑手都没有（回归用）");
    t.def("swarm.prob", p.prob, 0.0, 1.0, "每次接近一个路口时出骑手群的概率（D074：每个路口都掷骰，有灯无灯、红灯绿灯都算；D075：人定 0.35；录回放时带 --set swarm.prob=1）");
    t.def("swarm.cooldown_s", p.cooldownS, 0.0, 300.0, "出过一群后多久内不再出 s");
    t.def("swarm.trigger_m", p.triggerM, 10.0, 120.0, "离横向路中线多远时掷骰 m（D070）");
    t.def("swarm.view_half_deg", p.viewHalfDeg, 10.0, 80.0,
          "生成点按这个水平半视角算在画面外（度，D070；默认窗口骑行画面 1200 × 900、cam.fov 60 → 37.6°）");
    t.def("swarm.offscreen_m", p.offscreenM, 0.0, 20.0, "生成点再往视野外推多远 m");
    t.def("swarm.min_player_kmh", p.minPlayerKmh, 0.0, 40.0, "玩家车速低于这个不出 km/h");
    t.def("swarm.count_min", p.countMin, 1.0, 9.0, "横路是大路时每群最少几个人");
    t.def("swarm.count_max", p.countMax, 1.0, 9.0, "横路是大路时每群最多几个人（上限 9）");
    t.def("swarm.cols_min", p.colsMin, 1.0, 3.0, "横路是大路时最少排几列");
    t.def("swarm.cols_max", p.colsMax, 1.0, 3.0, "横路是大路时最多排几列（路宽不够时自动减少）");
    t.def("swarm.count_minor_min", p.countMinorMin, 1.0, 9.0, "横路是小路时每群最少几个人（D074：按路宽定人数）");
    t.def("swarm.count_minor_max", p.countMinorMax, 1.0, 9.0, "横路是小路时每群最多几个人");
    t.def("swarm.cols_minor_min", p.colsMinorMin, 1.0, 3.0, "横路是小路时最少排几列");
    t.def("swarm.cols_minor_max", p.colsMinorMax, 1.0, 3.0, "横路是小路时最多排几列");
    t.def("swarm.col_spacing", p.colSpacing, 0.8, 2.0, "列与列的横向间距 m");
    t.def("swarm.gap_min", p.gapMin, 0.5, 10.0, "同一列前后两人之间的空隙下限 m");
    t.def("swarm.gap_max", p.gapMax, 0.5, 10.0, "同一列前后两人之间的空隙上限 m");
    t.def("swarm.v_min_kmh", p.vMinKmh, 5.0, 40.0, "骑手车速下限 km/h（D070：v = v玩家 × L / D，限制在范围内）");
    t.def("swarm.v_max_kmh", p.vMaxKmh, 5.0, 45.0, "骑手车速上限 km/h");
    t.def("swarm.jitter", p.jitter, 0.0, 0.2, "每人车速在领头骑手上下抖多少（比例）");
    t.def("swarm.react_s", p.reactS, 0.0, 2.0, "骑手发现玩家挡路后多久才刹 s（默认假设 5，比汽车慢）");
    t.def("swarm.brake_max", p.brakeMax, 1.0, 10.0, "骑手最大刹车 m/s²");
    t.def("swarm.hit_stop_s", p.hitStopS, 0.0, 10.0, "骑手被撞后停多久 s");
    t.def("swarm.mass", p.mass, 50.0, 400.0, "骑手（人 + 车 + 箱子）质量 kg（默认假设 7）");
    t.def("swarm.despawn_after_m", p.despawnAfterM, 5.0, 200.0, "过了冲突点多远、并且看不到了就消失 m");
    // 第二阶段：动画（纯画面，不影响 CSV）
    t.def("swarm.pedal_m", 2.0, 0.5, 6.0, "踏板转一圈骑过多远 m（蹬车的快慢；默认假设 6）");
    t.def("swarm.scan_from_m", 18.0, 2.0, 60.0, "离冲突点 P 还有多远时开始左右看 m");
    t.def("swarm.scan_to_m", 6.0, 0.0, 40.0, "离冲突点 P 还有多远时看完、回正 m");
    t.def("swarm.look_m", 8.0, 0.0, 30.0, "离玩家多近时转头看玩家 m（默认假设 6）");
    t.def("swarm.look_max_deg", 70.0, 0.0, 90.0, "转头看玩家最多转多少度");
    t.def("swarm.look_tau", 0.15, 0.01, 1.0, "头追目标角度的时间常数 s（纯画面）");
    // 第三阶段：LOD（纯画面）。距离 = 骑手中心到骑行相机
    t.def("swarm.lod_near_m", 25.0, 1.0, 200.0, "骑手 LOD：这个距离以内画全零件 + 全部动画 m（默认假设 9）");
    t.def("swarm.lod_mid_m", 60.0, 1.0, 300.0, "骑手 LOD：这个距离以内画中档（7 个零件，只转车轮）m");
    t.def("swarm.lod_far_m", 120.0, 1.0, 500.0, "骑手 LOD：这个距离以内画远档（2 个盒子），再远不画 m");
    t.def("swarm.lod_hyst", 0.1, 0.0, 0.5, "LOD 换档的迟滞（比例）：往远换要超过门槛 ×(1+它)，往近换要低于门槛 ×(1−它)");
    t.def("swarm.lod_tint", 0.0, 0.0, 1.0, "1 = 按 LOD 档位上色（近绿、中黄、远红），骑手和汽车都按这个（调试用）");
}

ride::SwarmParams readSwarmTuning() {
    const auto& t = core::Tuning::instance();
    ride::SwarmParams p;
    p.enabled = t.f("swarm.enabled") > 0.5;
    p.prob = t.f("swarm.prob");
    p.cooldownS = t.f("swarm.cooldown_s");
    p.triggerM = t.f("swarm.trigger_m");
    p.viewHalfDeg = t.f("swarm.view_half_deg");
    p.offscreenM = t.f("swarm.offscreen_m");
    p.minPlayerKmh = t.f("swarm.min_player_kmh");
    p.countMin = static_cast<int>(std::lround(t.f("swarm.count_min")));
    p.countMax = std::max(p.countMin, static_cast<int>(std::lround(t.f("swarm.count_max"))));
    p.colsMin = static_cast<int>(std::lround(t.f("swarm.cols_min")));
    p.colsMax = std::max(p.colsMin, static_cast<int>(std::lround(t.f("swarm.cols_max"))));
    p.countMinorMin = static_cast<int>(std::lround(t.f("swarm.count_minor_min")));
    p.countMinorMax = std::max(p.countMinorMin, static_cast<int>(std::lround(t.f("swarm.count_minor_max"))));
    p.colsMinorMin = static_cast<int>(std::lround(t.f("swarm.cols_minor_min")));
    p.colsMinorMax = std::max(p.colsMinorMin, static_cast<int>(std::lround(t.f("swarm.cols_minor_max"))));
    p.colSpacing = t.f("swarm.col_spacing");
    p.gapMin = t.f("swarm.gap_min");
    p.gapMax = std::max(p.gapMin, t.f("swarm.gap_max"));
    p.vMinKmh = t.f("swarm.v_min_kmh");
    p.vMaxKmh = std::max(p.vMinKmh, t.f("swarm.v_max_kmh"));
    p.jitter = t.f("swarm.jitter");
    p.reactS = t.f("swarm.react_s");
    p.brakeMax = t.f("swarm.brake_max");
    p.hitStopS = t.f("swarm.hit_stop_s");
    p.mass = t.f("swarm.mass");
    p.despawnAfterM = t.f("swarm.despawn_after_m");
    p.camBackM = t.f("cam.distance");
    p.carLaneOuterM = t.f("cars.lane_offset") + 0.5 * t.f("cars.width_m");
    return p;
}

int SwarmRenderer::partsPerRider(int lvl) const {
    int n = 0;
    for (const RigPart& p : m_rig.parts()) n += (p.mask & kLodMask[std::clamp(lvl, 0, 2)]) ? 1 : 0;
    return n;
}

int SwarmRenderer::trianglesPerRider(int lvl) const {
    // 网格的三角形数：立方体 12，n 边形圆柱 = 侧面 2n + 两个端面各 n（扇形，见 cylinderData）
    int n = 0;
    for (const RigPart& p : m_rig.parts()) {
        if (!(p.mask & kLodMask[std::clamp(lvl, 0, 2)])) continue;
        n += p.mesh == RigMesh::Rounded ? int(roundedBody().indices.size()/3) :
             p.mesh == RigMesh::Cube ? 12 : p.mesh == RigMesh::Cyl ? 4 * 12 : 4 * 6;
    }
    return n;
}

void SwarmRenderer::draw(gfx::Shader& sh, const ride::RiderSwarm& sw, const std::vector<RiderPrev>& prev, double alpha,
                         const ride::RoadSurface* road, const glm::mat4& cullViewProj, bool overview,
                         const glm::dvec2& playerPos, double simNow, const glm::vec3& rideEye) {
    if (!m_tried) {
        m_tried = true;
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> idx;
        gfx::Mesh::cubeData(v, idx);
        m_cube.create(v, idx);
        cylinderData(12, v, idx);
        m_cyl.create(v, idx);
        cylinderData(6, v, idx);
        m_cyl6.create(v, idx);
        m_rounded.create(roundedBody().vertices,roundedBody().indices);
    }
    const auto& t = core::Tuning::instance();
    const double pedalM = t.f("swarm.pedal_m"), scanFrom = t.f("swarm.scan_from_m"), scanTo = t.f("swarm.scan_to_m");
    const double lookM = t.f("swarm.look_m"), lookMax = glm::radians(t.f("swarm.look_max_deg"));
    const float edges[3] = {static_cast<float>(t.f("swarm.lod_near_m")), static_cast<float>(t.f("swarm.lod_mid_m")),
                            static_cast<float>(t.f("swarm.lod_far_m"))};
    const float hyst = static_cast<float>(t.f("swarm.lod_hyst"));
    const bool tint = t.f("swarm.lod_tint") > 0.5;
    // 头部转动是纯画面的平滑（一阶低通），按场景时间走；不进物理、不影响回放
    const double frameDt = m_lastSim < 0.0 ? 0.0 : std::clamp(simNow - m_lastSim, 0.0, 0.1);
    m_lastSim = simNow;
    const float follow = static_cast<float>(1.0 - std::exp(-frameDt / std::max(0.01, t.f("swarm.look_tau"))));

    const gfx::Frustum fr(cullViewProj);
    m_instCube.clear();
    m_instCyl.clear();
    m_instCyl6.clear();
    m_instRounded.clear();
    m_lastVisible = 0;
    for (int& c : m_levelCount) c = 0;
    for (int& c : m_levelParts) c = 0;
    m_lastSwitches = 0;
    std::unordered_map<int, float> keep;
    std::unordered_map<int, int> keepLod;
    for (const ride::Rider& r : sw.riders()) {
        const ride::Swarm* s = sw.swarmOf(r);
        if (!s) continue;
        double x = r.x, dist = r.travelled;
        for (const RiderPrev& p : prev)
            if (p.uid == r.uid) {
                x = p.x + (r.x - p.x) * alpha;
                dist = p.travelled + (r.travelled - p.travelled) * alpha;
            }
        const glm::dvec2 c2 = s->center + s->dir * x + s->right * r.lat;
        const float y = road ? static_cast<float>(road->height(c2)) : 0.0f;
        const glm::vec3 c(static_cast<float>(c2.x), y, static_cast<float>(c2.y));
        // 头：目标角 = 离玩家近 → 看玩家；否则在 [scan_to, scan_from] 这段路上播「左看 → 右看 → 回正」
        // 模型车头朝 −Z：绕 Y 转 ψ，使 (0, 0, −1) → (d.x, 0, d.y)：ψ = atan2(−d.x, −d.y)
        const float yaw = static_cast<float>(std::atan2(-s->dir.x, -s->dir.y));
        const glm::mat4 base = glm::rotate(glm::translate(glm::mat4(1.0f), c), yaw, glm::vec3(0, 1, 0));
        float target = 0.0f;
        const glm::dvec2 toPlayer = playerPos - c2;
        if (glm::length(toPlayer) < lookM) {
            const glm::dvec2 left(-static_cast<double>(base[0].x), -static_cast<double>(base[0].z));  // 车身 −x 在世界里
            const double ang = std::atan2(glm::dot(toPlayer, left), glm::dot(toPlayer, s->dir));
            target = static_cast<float>(std::clamp(ang, -lookMax, lookMax));
        } else if (scanFrom > scanTo) {
            const double toP = s->xP - x;  // 离冲突点还有多远
            target = m_rig.scanYaw(static_cast<float>(std::clamp((scanFrom - toP) / (scanFrom - scanTo), 0.0, 1.0)));
        }
        auto it = m_headYaw.find(r.uid);
        float head = it == m_headYaw.end() ? target : it->second;
        head += (target - head) * follow;
        keep[r.uid] = head;

        // LOD：先选档（看不见的骑手也要更新档位，转回来时迟滞照样起作用），再做视锥剔除
        const auto lit = m_lod.find(r.uid);
        const int lvl = gfx::pickLod(lit == m_lod.end() ? -1 : lit->second,
                                     glm::length(c + glm::vec3(0.0f, 1.0f, 0.0f) - rideEye), edges, 3, hyst);
        keepLod[r.uid] = lvl;
        if (lit != m_lod.end() && lit->second != lvl) ++m_lastSwitches;
        if (lvl >= 3) continue;  // 比远档还远：不画
        if (!overview && !fr.sphereVisible(c + glm::vec3(0.0f, 1.0f, 0.0f), 1.6f)) continue;
        ++m_lastVisible;
        ++m_levelCount[lvl];
        // 零件树的原点在后轮着地点，骑手的位置是车的中心：往后挪半个轴距
        const glm::mat4 root = base * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.0f, 0.6f));
        const glm::vec3 jacket = kJacket[static_cast<size_t>(std::clamp(r.color, 0, 5))];
        glm::vec3 pal[kColCount]{};
        pal[kColTape] = glm::vec3(.96f,.96f,.90f);
        pal[kColPanel] = jacket*.52f;
        pal[kColFrame] = kSpoke;
        pal[kColDark] = kBike;
        pal[kColWheel] = kWheel;
        pal[kColJacket] = jacket;
        pal[kColPants] = kPants;
        pal[kColSkin] = kSkin;
        pal[kColHelmet] = jacket;
        pal[kColBox] = jacket * 0.9f + glm::vec3(0.08f);
        if (tint)
            for (glm::vec3& col : pal) col = col * 0.35f + kLodTint[lvl] * 0.65f;  // 留一点原来的明暗，看得出零件
        // 蹬车：踏板转角由骑过的距离算（和帧率无关）；车轮转角 = 距离 / 半径（向前滚是绕 x 的负方向）
        const float pedal = static_cast<float>(std::fmod(dist / pedalM, 1.0) * 360.0);
        const float wheel = static_cast<float>(-std::fmod(dist / RiderRig::kWheelR, 2.0 * 3.14159265358979));
        if (lvl == 0)
            m_rig.poseNpc(pedal, wheel, head, m_euler);   // 近档：蹬车、转车轮、扭头
        else
            m_rig.poseStatic(lvl == 1 ? wheel : 0.0f, m_euler);  // 中档只转车轮；远档不动
        m_rig.emit(root, m_euler, kLodMask[lvl], [&](RigMesh mesh, const glm::mat4& model, int color) {
            gfx::InstanceData d;
            d.model = model;
            d.color = pal[color];
            (mesh == RigMesh::Rounded ? m_instRounded : mesh == RigMesh::Cyl ? m_instCyl :
             mesh == RigMesh::Cyl6 ? m_instCyl6 : m_instCube).push_back(d);
            ++m_levelParts[lvl];
        });
    }
    m_headYaw.swap(keep);  // 消失的骑手的状态一起丢掉
    m_lod.swap(keepLod);
    m_lastParts = static_cast<int>(m_instCube.size() + m_instCyl.size() + m_instCyl6.size() + m_instRounded.size());
    m_lastTris = 0;
    m_lastDraws = 0;
    for (auto [mesh, inst] : {std::pair{&m_cube, &m_instCube}, std::pair{&m_cyl, &m_instCyl}, std::pair{&m_cyl6, &m_instCyl6},
                              std::pair{&m_rounded,&m_instRounded}}) {
        mesh->setInstances(*inst);
        mesh->draw();  // 实例数为 0 时不发 draw call
        m_lastTris += static_cast<long long>(mesh->indexCount() / 3) * static_cast<long long>(inst->size());
        m_lastDraws += inst->empty() ? 0 : 1;
    }
    (void)sh;
}

void SwarmMetrics::registerCols(core::Metrics& m) {
    count = m.column("swarm.riders");       // 当前骑手数
    events = m.column("swarm.events");      // 累计出了几群
    rolls = m.column("swarm.rolls");        // 累计掷了几次骰
    nearest = m.column("swarm.nearest_m");  // 玩家车身中心到最近一个骑手碰撞盒的距离 m（没有骑手 −1）
    hits = m.column("swarm.hits");          // 玩家撞上骑手（交换了动量）的累计次数
    hash = m.column("swarm.hash");          // 全体骑手位置、车速的哈希（低 32 位；确定性检查用）
    riderHit = m.column("ride.rider_hit");  // 这一步和骑手：0 无，1 轻碰，2 撞车
    trigger = m.column("swarm.trigger");    // 最近一次掷骰的结果（ride::TriggerResult 的编号）
}

void SwarmMetrics::write(core::Metrics& m, const ride::RiderSwarm& sw, const ride::Vehicle::State& s, int riderHits,
                         int riderHitEvent) const {
    double best = 1e9;
    const ride::Obb2 body = ride::Vehicle::bodyObb(s);
    for (const ride::Rider& r : sw.riders()) {
        const ride::Obb2 b = sw.riderObb(r);
        const glm::dvec2 rel = body.center - b.center;
        const double ex = std::max(0.0, std::abs(glm::dot(rel, b.u)) - b.halfU);
        const double ey = std::max(0.0, std::abs(glm::dot(rel, b.v)) - b.halfV);
        best = std::min(best, std::sqrt(ex * ex + ey * ey));
    }
    m.set(count, static_cast<double>(sw.riders().size()));
    m.set(events, static_cast<double>(sw.events()));
    m.set(rolls, static_cast<double>(sw.rolls()));
    m.set(nearest, sw.riders().empty() ? -1.0 : best);
    m.set(hits, static_cast<double>(riderHits));
    m.set(hash, static_cast<double>(sw.hash() & 0xffffffffULL));
    m.set(riderHit, static_cast<double>(riderHitEvent));
    m.set(trigger, static_cast<double>(static_cast<int>(sw.lastTrigger().result)));
}

}  // namespace game
