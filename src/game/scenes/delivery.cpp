#include "game/scenes/delivery.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <glm/gtc/matrix_transform.hpp>

#include "core/input.h"
#include "core/metrics.h"
#include "core/tuning.h"

namespace game {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kRingSegments = 32;
constexpr double kBikeCenter = 0.6;  // 后轮着地点到车身中点 m（光圈判定按车身中点）

// 秒 → "m:ss"
void fmtTime(char* buf, size_t n, double s) {
    const int t = static_cast<int>(std::floor(std::max(0.0, s) + 0.5));
    std::snprintf(buf, n, "%d:%02d", t / 60, t % 60);
}

// 一个绕 Y 轴转 yaw、中心在 c、尺寸 size 的盒子
gfx::InstanceData box(const glm::vec3& c, float yaw, const glm::vec3& size, const glm::vec3& color) {
    gfx::InstanceData d;
    d.model = glm::translate(glm::mat4(1.0f), c) * glm::rotate(glm::mat4(1.0f), yaw, glm::vec3(0, 1, 0)) *
              glm::scale(glm::mat4(1.0f), size);
    d.color = color;
    return d;
}

}  // namespace

DeliveryScene::DeliveryScene(std::uint64_t seed) : CityScene(seed), m_picker(seed) {
    auto& t = core::Tuning::instance();
    const OrderParams op;
    t.def("order.dist_min", op.distMin, 50.0, 3000.0, "路线长度下限 m（design：600–800；起点和目的地一起抽，D055）");
    t.def("order.dist_max", op.distMax, 50.0, 3000.0, "路线长度上限 m");
    t.def("order.cruise_kmh", op.cruiseKmh, 5.0, 40.0, "时限按这个车速算理想用时 km/h（design：25）");
    t.def("order.limit_factor", op.limitFactor, 1.0, 3.0, "时限系数：时限 = 路线长度 ÷ 巡航速度 × 它（design 订单 1：1.6）");
    t.def("order.far_fraction", op.farFraction, 0.01, 1.0, "下一单从当前位置够不着下限时，从最远的这么多比例的候选点里抽（D055）");
    const SessionRules sr;
    t.def("order.card_s", sr.cardS, 0.0, 10.0, "接单卡片显示多久 s，期间车被按住、计时不走（design：3 秒）");
    t.def("order.stop_kmh", sr.stopKmh, 0.1, 10.0, "光圈里车速低于它算停住 km/h");
    t.def("order.stop_hold_s", sr.stopHoldS, 0.0, 3.0, "在光圈里停住要连续保持多久 s 才算送达");
    t.def("order.ring_radius", 3.0, 1.0, 8.0, "目的地光圈半径 m（车身中点进圈算在圈里）");
    t.def("order.beam_height", 60.0, 0.0, 150.0, "目的地光柱高度 m（比最高的楼高，隔着楼也能看到方向；不受雾影响）");
    const NavParams np;
    t.def("order.uturn_penalty", np.uturnPenalty, 0.0, 200.0, "导航：往车身后方走的额外代价 m（防止箭头在路段中点来回跳）");
    const SpotParams spp;
    t.def("order.junction_clear", spp.junctionClear, 0.0, 30.0, "起点和目的地离路口方块边至少多远 m");
    t.def("order.curb_inset", spp.curbInset, 0.5, 4.0, "起点和目的地离路缘多远 m（车道偏移 = 路宽/2 − 它）");

    rebuildNetwork();
    OrderPlan p;
    if (m_picker.pickFirst(m_graph, m_spots, readOrderParams(), p)) beginOrder(p);
}

OrderParams DeliveryScene::readOrderParams() const {
    const auto& t = core::Tuning::instance();
    OrderParams p;
    p.distMin = t.f("order.dist_min");
    p.distMax = std::max(p.distMin, t.f("order.dist_max"));
    p.cruiseKmh = t.f("order.cruise_kmh");
    p.limitFactor = t.f("order.limit_factor");
    p.farFraction = t.f("order.far_fraction");
    return p;
}

SessionRules DeliveryScene::readRules() const {
    const auto& t = core::Tuning::instance();
    SessionRules r;
    r.cardS = t.f("order.card_s");
    r.stopKmh = t.f("order.stop_kmh");
    r.stopHoldS = t.f("order.stop_hold_s");
    return r;
}

NavParams DeliveryScene::readNavParams() const {
    NavParams p;
    p.uturnPenalty = core::Tuning::instance().f("order.uturn_penalty");
    return p;
}

void DeliveryScene::rebuildNetwork() {
    const auto& t = core::Tuning::instance();
    m_layoutHash = layout().hash();
    m_graph = buildRoadGraph(layout());
    SpotParams sp;
    sp.junctionClear = t.f("order.junction_clear");
    sp.curbInset = t.f("order.curb_inset");
    // 光圈里不能有减速带、坑洼、井盖：停车时正好压在坑里，送达的那一下也会颠
    const ride::RoadSurface* rs = road();
    const double clear = t.f("order.ring_radius") + 1.0;
    m_spots = orderSpots(m_graph, sp, [&](const glm::dvec2& p) {
        if (!rs) return false;
        for (const auto& b : rs->bumps()) {
            const glm::dvec2 ab = b.b - b.a;
            const double u = std::clamp(glm::dot(p - b.a, ab) / glm::dot(ab, ab), 0.0, 1.0);
            if (glm::length(p - (b.a + ab * u)) < clear + b.width * 0.5) return true;
        }
        for (const auto& d : rs->dips())
            if (glm::length(p - d.center) < clear + d.radius) return true;
        return false;
    });
    std::fprintf(stderr, "[INFO] delivery：路网 %zu 个路口、%zu 段路，候选点 %zu 个\n", m_graph.nodes.size(),
                 m_graph.segs.size(), m_spots.size());
    // 杂物不在这里摆：每一单开始时只避开这一单的起点和目的地（beginOrder，D067）
}

void DeliveryScene::beginOrder(const OrderPlan& plan) {
    m_plan = plan;
    m_field = DistanceField(m_graph, plan.dest.pos);
    setStartPose(glm::dvec3(plan.start.world.x, m_startY, plan.start.world.y), plan.start.heading);
    restartRide();
    // T017（D067，Q43 选 C）：每一单开始时重新摆一遍杂物，只避开这一单的起点（也就是接单时车停的位置）
    // 和目的地，各 clutter.spot_clear_m。避开全部 433 个候选点会让 delivery 几乎没有杂物（D066 → Q43）。
    // 先抽后查：随机数照抽，只是这两处附近的组被跳过，所以别处的杂物和 city 同一种子一位不差；
    // 重新摆也就顺带把上一单撞乱的杂物放回原位（默认假设 8）
    setClutterSpots({plan.start.world, plan.dest.world});
    clearSwarm();  // T018：骑手群是事件，每单开始时清空（随机数流接着往下走）
    m_session.restart(plan.limitS);
    ++m_orderIndex;
    updateNav();
    std::fprintf(stderr, "[INFO] delivery 第 %d 单：起点 (%.1f, %.1f)，目的地 (%.1f, %.1f)，路线 %.0f m，时限 %.0f s\n",
                 m_orderIndex, plan.start.world.x, plan.start.world.y, plan.dest.world.x, plan.dest.world.y, plan.routeM,
                 plan.limitS);
    // 路线上的路口（自测和写回放时对照用）
    std::string pts;
    for (size_t i = 1; i + 1 < m_nav.route.size(); ++i) {
        char b[48];
        std::snprintf(b, sizeof(b), " (%.0f, %.0f)", m_nav.route[i].x, m_nav.route[i].y);
        pts += b;
    }
    std::fprintf(stderr, "[INFO] delivery 路线经过路口：%s；第一个动作 %s（%.0f m）\n", pts.empty() ? " 无" : pts.c_str(),
                 turnName(m_nav.turn), m_nav.turnDist);
}

bool DeliveryScene::inRing() const {
    const auto& s = rideState();
    const glm::dvec2 c = glm::dvec2(s.pos.x, s.pos.z) + headingDir(s.heading) * kBikeCenter;
    return glm::length(c - m_plan.dest.world) < core::Tuning::instance().f("order.ring_radius");
}

void DeliveryScene::updateNav() {
    if (!m_field.valid()) return;
    const auto& s = rideState();
    m_nav = navigate(m_graph, m_field, readNavParams(), glm::dvec2(s.pos.x, s.pos.z), s.heading);
}

void DeliveryScene::beforeVehicleStep(ride::VehicleControls& c, double /*dt*/) {
    // 接单卡片和结算时车被按住：所有操作清零（包括「停稳后再按 S」进推车）
    if (m_session.holdsVehicle()) c = ride::VehicleControls{};
}

void DeliveryScene::fixedUpdate(const core::InputState& input, double dt) {
    using core::Key;
    if (input.wasPressed(Key::Restart)) {
        // 基类会把车放回本单起点、箱子复原；这里只把这一单的计时清零
        m_session.restart(m_plan.limitS);
    } else if (input.wasPressed(Key::NextOrder) && m_session.phase() == Session::Phase::Settled) {
        // 下一单：从车当前的位置出发（D054），只抽目的地
        const auto& s = rideState();
        m_startY = s.pos.y;
        OrderPlan p;
        if (m_picker.pickNext(m_graph, m_spots, readOrderParams(), glm::dvec2(s.pos.x, s.pos.z), s.heading, p))
            beginOrder(p);
        m_startY = 0.0;
    }
    CityScene::fixedUpdate(input, dt);
    if (layout().hash() != m_layoutHash) {
        // F1 改了城市参数，城市重新生成了：路网、候选点都变了，重新抽第一单
        rebuildNetwork();
        OrderPlan p;
        if (m_picker.pickFirst(m_graph, m_spots, readOrderParams(), p)) beginOrder(p);
    }
    updateNav();
    SessionSample x;
    x.inRing = inRing();
    x.speed = rideState().speed;
    x.soup = boxScene().soupFraction();
    x.fries = boxScene().fries().fraction();
    m_session.step(readRules(), x, dt);
}

void DeliveryScene::registerMetrics(core::Metrics& m) {
    CityScene::registerMetrics(m);
    auto& c = m_ordCols;
    c.index = m.column("order.index");          // 第几单
    c.phase = m.column("order.phase");          // 0 接单卡片 / 1 骑行 / 2 结算
    c.time = m.column("order.time_s");          // 计时
    c.limit = m.column("order.limit_s");        // 时限
    c.route = m.column("order.route_m");        // 路线长度
    c.remain = m.column("order.remain_m");      // 到目的地还有多远
    c.inRing = m.column("order.in_ring");
    c.hold = m.column("order.hold_s");          // 在光圈里停住了多久
    c.integrity = m.column("order.integrity");  // 结算时的完好度（结算前为 -1）
    c.turn = m.column("nav.turn");              // 0 直行 / 1 左 / 2 右 / 3 掉头 / 4 目的地在这段路上
    c.turnDist = m.column("nav.turn_m");        // 离下一个动作多远
    c.destX = m.column("order.dest_x");
    c.destZ = m.column("order.dest_z");
}

void DeliveryScene::writeMetrics(core::Metrics& m) const {
    CityScene::writeMetrics(m);
    const auto& c = m_ordCols;
    m.set(c.index, m_orderIndex);
    m.set(c.phase, static_cast<double>(static_cast<int>(m_session.phase())));
    m.set(c.time, m_session.time());
    m.set(c.limit, m_session.limit());
    m.set(c.route, m_plan.routeM);
    m.set(c.remain, m_nav.remain);
    m.set(c.inRing, inRing() ? 1.0 : 0.0);
    m.set(c.hold, m_session.holdTime());
    m.set(c.integrity, m_session.phase() == Session::Phase::Settled ? m_session.result().integrity : -1.0);
    m.set(c.turn, static_cast<double>(static_cast<int>(m_nav.turn)));
    m.set(c.turnDist, m_nav.turnDist);
    m.set(c.destX, m_plan.dest.world.x);
    m.set(c.destZ, m_plan.dest.world.y);
}

// ---------------------------------------------------------------- 画面

void DeliveryScene::drawWorld() {
    CityScene::drawWorld();
    if (viewFrame().shadowPass) return;  // T021：光圈和光柱是发光的路标，不投影子
    if (!m_glTried) {
        m_glTried = true;
        m_shader.load("shaders/instanced.vert", "shaders/instanced.frag");
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        gfx::Mesh::cubeData(v, i);
        m_ringMesh.create(v, i);
        m_beamMesh.create(v, i);
    }
    if (!m_shader.loaded()) return;
    const auto& t = core::Tuning::instance();
    const float r = static_cast<float>(t.f("order.ring_radius"));
    const glm::vec3 c(static_cast<float>(m_plan.dest.world.x), 0.0f, static_cast<float>(m_plan.dest.world.y));
    const glm::vec3 green(0.25f, 1.0f, 0.55f);

    // 光圈：32 段扁平的小盒子围成一圈，贴着路面
    std::vector<gfx::InstanceData> ring;
    const float segLen = 2.0f * static_cast<float>(kPi) * r / kRingSegments * 1.08f;
    for (int k = 0; k < kRingSegments; ++k) {
        const float a = 2.0f * static_cast<float>(kPi) * (static_cast<float>(k) + 0.5f) / kRingSegments;
        const glm::vec3 p = c + glm::vec3(r * std::cos(a), 0.04f, r * std::sin(a));
        // 盒子的局部 z 轴沿圆的切线：切线方向 (−sin a, cos a)，绕 Y 转 yaw 把 +Z 转到 (sin yaw, cos yaw)
        ring.push_back(box(p, std::atan2(-std::sin(a), std::cos(a)), glm::vec3(0.3f, 0.06f, segLen), green));
    }
    // 调试视图：路线（黄色长条）和目的地标记（绿色大方块），几百米高处也看得见
    if (debugViewOn()) {
        for (size_t i = 0; i + 1 < m_nav.route.size(); ++i) {
            const glm::dvec2 a = m_nav.route[i], b = m_nav.route[i + 1];
            const glm::dvec2 d = b - a;
            const double len = glm::length(d);
            if (len < 1e-3) continue;
            const glm::vec3 mid(static_cast<float>((a.x + b.x) * 0.5), 1.0f, static_cast<float>((a.y + b.y) * 0.5));
            ring.push_back(box(mid, static_cast<float>(std::atan2(d.x, d.y)), glm::vec3(3.0f, 2.0f, static_cast<float>(len)),
                               glm::vec3(1.0f, 0.85f, 0.1f)));
        }
        ring.push_back(box(c + glm::vec3(0, 2.0f, 0), 0.0f, glm::vec3(10.0f, 4.0f, 10.0f), green));
    }
    applyFrameUniforms(m_shader);
    m_shader.set("uOverrideAlpha", 0.0f);
    m_ringMesh.setInstances(ring);
    m_ringMesh.draw();

    // 光柱：半透明，最后画，只混合不写深度（不挡住后面的楼和车）。分两遍画（「透视」路标的常见做法）：
    //   ① 关掉深度测试、很淡：被楼挡住的部分也透出来一点，远处隔着楼也知道往哪走；
    //   ② 打开深度测试、正常浓度：没被挡住的部分更亮，近处的楼和车照常挡住它，前后关系不乱
    const float h = static_cast<float>(t.f("order.beam_height"));
    if (h > 0.0f) {
        // 宽度随离相机的距离变宽（至少 2 m）：远处在屏幕上也有十几个像素宽，不会细成一根线
        const float wBeam = std::max(2.0f, 0.02f * glm::length(glm::vec2(c.x - viewFrame().eye.x, c.z - viewFrame().eye.z)));
        m_beamMesh.setInstances({box(c + glm::vec3(0, h * 0.5f, 0), 0.0f, glm::vec3(wBeam, h, wBeam), green)});
        m_shader.set("uOverrideColor", glm::vec3(0.35f, 1.0f, 0.6f));
        m_shader.set("uFogDensity", 0.0f);  // 光柱是路标：不让雾把它吞掉（几百米外雾已经有七八成）
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glDisable(GL_DEPTH_TEST);
        m_shader.set("uOverrideAlpha", 0.3f);
        m_beamMesh.draw();
        glEnable(GL_DEPTH_TEST);
        m_shader.set("uOverrideAlpha", 0.4f);
        m_beamMesh.draw();
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        m_shader.set("uOverrideAlpha", 0.0f);
    }
}

void DeliveryScene::drawRideHud(const ui::Rect& r, int windowHeight, double alpha) {
    RideFlatScene::drawRideHud(r, windowHeight, alpha);
    float x0, y0, x1, y1;
    rectToImGui(r, windowHeight, x0, y0, x1, y1);
    if (m_session.phase() == Session::Phase::Card) drawCard(x0, y0, x1, y1);
    else if (m_session.phase() == Session::Phase::Settled) drawSettlement(x0, y0, x1, y1);
}

namespace {
constexpr ImGuiWindowFlags kOverlayFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                           ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
                                           ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoInputs |
                                           ImGuiWindowFlags_AlwaysAutoResize;
void beginOverlay(const char* id, float x0, float y0, float x1, float y1) {
    ImGui::SetNextWindowPos(ImVec2((x0 + x1) * 0.5f, (y0 + y1) * 0.42f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowBgAlpha(0.88f);
    ImGui::Begin(id, nullptr, kOverlayFlags);
}
}  // namespace

void DeliveryScene::drawCard(float x0, float y0, float x1, float y1) const {
    beginOverlay("##order_card", x0, y0, x1, y1);
    char lim[16];
    fmtTime(lim, sizeof(lim), m_plan.limitS);
    ImGui::SetWindowFontScale(1.6f);
    ImGui::TextColored(ImVec4(1.0f, 0.82f, 0.25f, 1.0f), "新订单 #%d", m_orderIndex);
    ImGui::SetWindowFontScale(1.15f);
    ImGui::Separator();
    ImGui::Text("餐品：一碗汤 + 一盒薯条");
    ImGui::Text("目的地：地上的绿色光圈（看光柱）");
    ImGui::Text("路线 %.0f m    时限 %s", m_plan.routeM, lim);
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.6f, 0.9f, 1.0f, 1.0f), "%.0f 秒后出发", std::ceil(std::max(0.0, m_session.cardLeft(readRules()) - 1e-6)));
    ImGui::TextDisabled("进光圈停稳就算送到");
    ImGui::End();
}

void DeliveryScene::drawSettlement(float x0, float y0, float x1, float y1) const {
    const SessionResult& res = m_session.result();
    beginOverlay("##order_result", x0, y0, x1, y1);
    char t[16], lim[16];
    fmtTime(t, sizeof(t), res.timeS);
    fmtTime(lim, sizeof(lim), res.limitS);
    ImGui::SetWindowFontScale(1.6f);
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.6f, 1.0f), "送达！第 %d 单", m_orderIndex);
    ImGui::SetWindowFontScale(1.15f);
    ImGui::Separator();
    ImGui::Text("用时    %s   （时限 %s）", t, lim);
    if (res.late()) {
        char over[16];
        fmtTime(over, sizeof(over), res.timeS - res.limitS);
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "超时 %s", over);
    } else {
        ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.6f, 1.0f), "准时");
    }
    ImGui::Text("汤      %.0f%%", res.soup * 100.0);
    ImGui::Text("薯条    %.0f%%", res.fries * 100.0);
    ImGui::SetWindowFontScale(1.4f);
    ImGui::Text("完好度  %.0f%%", res.integrity * 100.0);
    ImGui::SetWindowFontScale(1.0f);
    ImGui::Spacing();
    ImGui::TextDisabled("R 重来这一单      Enter 下一单");
    ImGui::End();
}

void DeliveryScene::drawArrow(Turn turn, float cx, float cy, float s) const {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 col = turn == Turn::UTurn ? IM_COL32(255, 170, 60, 255) : IM_COL32(90, 205, 255, 255);
    const float th = s * 0.13f;
    auto line = [&](std::initializer_list<ImVec2> pts) {
        dl->PathClear();
        for (const auto& p : pts) dl->PathLineTo(p);
        dl->PathStroke(col, 0, th);
    };
    switch (turn) {
        case Turn::Straight:
            line({ImVec2(cx, cy + 0.45f * s), ImVec2(cx, cy - 0.2f * s)});
            dl->AddTriangleFilled(ImVec2(cx, cy - 0.5f * s), ImVec2(cx - 0.25f * s, cy - 0.17f * s), ImVec2(cx + 0.25f * s, cy - 0.17f * s), col);
            break;
        case Turn::Left:
        case Turn::Right: {
            const float k = turn == Turn::Right ? 1.0f : -1.0f;  // 右转往 +x，左转镜像
            line({ImVec2(cx - k * 0.15f * s, cy + 0.45f * s), ImVec2(cx - k * 0.15f * s, cy - 0.05f * s), ImVec2(cx + k * 0.2f * s, cy - 0.05f * s)});
            dl->AddTriangleFilled(ImVec2(cx + k * 0.48f * s, cy - 0.05f * s), ImVec2(cx + k * 0.18f * s, cy - 0.3f * s),
                                  ImVec2(cx + k * 0.18f * s, cy + 0.2f * s), col);
            break;
        }
        case Turn::UTurn:
            dl->PathClear();
            dl->PathLineTo(ImVec2(cx + 0.25f * s, cy + 0.45f * s));
            dl->PathLineTo(ImVec2(cx + 0.25f * s, cy - 0.1f * s));
            dl->PathArcTo(ImVec2(cx, cy - 0.1f * s), 0.25f * s, 0.0f, -static_cast<float>(kPi), 16);  // 屏幕 y 向下：经过正上方
            dl->PathLineTo(ImVec2(cx - 0.25f * s, cy + 0.12f * s));
            dl->PathStroke(col, 0, th);
            dl->AddTriangleFilled(ImVec2(cx - 0.25f * s, cy + 0.45f * s), ImVec2(cx - 0.5f * s, cy + 0.12f * s), ImVec2(cx, cy + 0.12f * s), col);
            break;
        case Turn::Arrive:
            dl->AddCircle(ImVec2(cx, cy), 0.32f * s, IM_COL32(80, 255, 140, 255), 32, th);
            dl->AddCircleFilled(ImVec2(cx, cy), 0.12f * s, IM_COL32(80, 255, 140, 255), 24);
            break;
    }
}

void DeliveryScene::drawPhoneContents() {
    // T011：撞车和推车的状态放在最上面，玩家一眼就知道为什么动不了
    const auto& s = vehicle().state();
    if (s.crashTimer > 0)
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "撞车！%.1f 秒后可以起步", s.crashTimer);
    else if (s.walking)
        ImGui::TextColored(ImVec4(0.4f, 0.85f, 1.0f, 1.0f), "推车中：S 后退  A/D 转车头  W 上车");

    ImGui::Text("订单 #%d   汤 + 薯条", m_orderIndex);
    char buf[16];
    switch (m_session.phase()) {
        case Session::Phase::Card:
            ImGui::TextColored(ImVec4(1.0f, 0.82f, 0.25f, 1.0f), "接单中…… %.0f 秒后出发",
                               std::ceil(std::max(0.0, m_session.cardLeft(readRules()) - 1e-6)));
            break;
        case Session::Phase::Riding: {
            const double left = m_session.limit() - m_session.time();
            ImGui::SetWindowFontScale(1.5f);
            if (left >= 0) {
                fmtTime(buf, sizeof(buf), left);
                ImGui::Text("剩余 %s", buf);
            } else {
                fmtTime(buf, sizeof(buf), -left);
                ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "超时 %s", buf);
            }
            ImGui::SetWindowFontScale(1.0f);
            break;
        }
        case Session::Phase::Settled:
            ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.6f, 1.0f), "已送达");
            break;
    }
    ImGui::Separator();

    // 导航箭头：占一块正方形区域，箭头画在中间
    const float w = ImGui::GetContentRegionAvail().x;
    const float size = std::min(w * 0.55f, 120.0f);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    drawArrow(m_nav.turn, p.x + w * 0.5f, p.y + size * 0.55f, size);
    ImGui::Dummy(ImVec2(w, size * 1.1f));
    ImGui::SetWindowFontScale(1.3f);
    switch (m_nav.turn) {
        case Turn::Straight: ImGui::Text("沿路直行"); break;
        case Turn::Left: ImGui::Text("前方 %.0f m 左转", m_nav.turnDist); break;
        case Turn::Right: ImGui::Text("前方 %.0f m 右转", m_nav.turnDist); break;
        case Turn::UTurn: ImGui::TextColored(ImVec4(1.0f, 0.67f, 0.25f, 1.0f), "掉头"); break;
        case Turn::Arrive: ImGui::Text("目的地在前方 %.0f m", m_nav.turnDist); break;
    }
    ImGui::SetWindowFontScale(1.0f);
    ImGui::Text("到目的地 %.0f m", m_nav.remain);
    ImGui::TextDisabled("R 重来这一单");
}

void DeliveryScene::debugUI() {
    CityScene::debugUI();
    ImGui::SeparatorText("delivery");
    ImGui::Text("第 %d 单  阶段 %d  计时 %.1f / %.1f s  停住 %.2f s", m_orderIndex, static_cast<int>(m_session.phase()),
                m_session.time(), m_session.limit(), m_session.holdTime());
    ImGui::Text("路线 %.0f m  剩余 %.0f m  下一个动作 %s（%.0f m）", m_plan.routeM, m_nav.remain, turnName(m_nav.turn), m_nav.turnDist);
    ImGui::Text("目的地 (%.1f, %.1f)  在光圈里 %s  候选点 %zu", m_plan.dest.world.x, m_plan.dest.world.y, inRing() ? "是" : "否",
                m_spots.size());
}

}  // namespace game
