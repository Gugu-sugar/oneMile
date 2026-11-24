#include "game/scenes/road_test.h"

#include <glad/gl.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {
namespace {

// 段内各事件离段起点的距离 m
constexpr double kBumpAt = 45.0;
constexpr double kManholeAt = 70.0;
constexpr double kPotholeAt = 95.0;
constexpr double kCurbUpAt = 120.0;
constexpr double kCurbDownAt = 130.0;
constexpr double kLead = 20.0;     // 下一段的车速提前这么远开始渐变
constexpr double kRampAccel = 2.0; // 自动驾驶改变车速的快慢 m/s²
constexpr double kHalfWidth = 4.0; // 跑道半宽 m（减速带、人行道横跨整条跑道）
constexpr float kCurbTop = 0.15f;  // 和城市的人行道一样高

double stageSpeed(int stage) { return stage < RoadTestScene::kStages ? 10.0 * (stage + 1) / 3.6 : 0.0; }

}  // namespace

RoadTestScene::RoadTestScene() {
    auto& t = core::Tuning::instance();
    defRoadTuning();
    t.def("road_test.auto", 1.0, 0.0, 1.0, "测试跑道：1 = 自动驾驶（10/20/30/40 km/h 四段，每段复位箱子）；0 = 自己骑");
    rebuild(readRoadTuning());
    m_auto = t.f("road_test.auto") > 0.5;
}

void RoadTestScene::rebuild(const ride::RoadParams& p) {
    m_params = p;
    m_road.clear();
    for (int k = 0; k < kStages; ++k) {
        const double z0 = -k * kStageLen;  // 段起点（车往 -Z 走，距离 d 处的 z = −d）
        ride::RoadBump b;
        b.a = {-kHalfWidth, z0 - kBumpAt};
        b.b = {kHalfWidth, z0 - kBumpAt};
        b.width = p.bumpW;
        b.height = p.bumpH;
        m_road.addBump(b);
        m_road.addDip({ride::RoadDip::Kind::Manhole, {0.0, z0 - kManholeAt}, p.manholeR, p.manholeDepth});
        m_road.addDip({ride::RoadDip::Kind::Pothole, {0.0, z0 - kPotholeAt}, 0.5 * (p.potholeRMin + p.potholeRMax),
                       0.5 * (p.potholeDepthMin + p.potholeDepthMax)});
        m_road.addStep({{{-kHalfWidth, z0 - kCurbDownAt}, {kHalfWidth, z0 - kCurbUpAt}}, kCurbTop});
    }
    m_road.setCurbBevel(p.curbBevel);
    m_road.finalize();

    m_instances.clear();
    for (const auto& s : m_road.steps()) {
        const glm::dvec2 c = s.rect.center(), sz = s.rect.size();
        gfx::InstanceData d;
        d.model = glm::translate(glm::mat4(1.0f), glm::vec3(static_cast<float>(c.x), kCurbTop * 0.5f, static_cast<float>(c.y))) *
                  glm::scale(glm::mat4(1.0f), glm::vec3(static_cast<float>(sz.x), kCurbTop, static_cast<float>(sz.y)));
        d.color = glm::vec3(0.72f, 0.70f, 0.66f);  // 人行道颜色（同城市）
        m_instances.push_back(d);
        appendCurbRamps(s.rect, kCurbTop, p.curbBevel, d.color, m_instances);  // F015：斜坡也画出来
    }
    appendRoadFxInstances(m_road, m_instances);
}

int RoadTestScene::stageAt(double dist) const {
    if (dist < 0) return 0;
    return std::min(kStages, static_cast<int>(std::floor(dist / kStageLen)));
}

void RoadTestScene::registerMetrics(core::Metrics& m) {
    RideFlatScene::registerMetrics(m);
    m_roadCols.registerCols(m);
    m_colStage = m.column("road.stage");         // 第几段（0..3 对应 10..40 km/h；4 = 跑完）
    m_colTarget = m.column("road.target_kmh");   // 自动驾驶给的车速 km/h
}

void RoadTestScene::fixedUpdate(const core::InputState& input, double dt) {
    const ride::RoadParams p = readRoadTuning();
    if (!(p == m_params)) rebuild(p);
    m_auto = core::Tuning::instance().f("road_test.auto") > 0.5;
    if (input.wasPressed(core::Key::Restart)) {
        m_stage = 0;
        m_cmdSpeed = 0;
    }
    RideFlatScene::fixedUpdate(input, dt);
    // 进入新的一段：箱子复位（汤加满、薯条重新撒好落定），这一段的数字和上一段互不影响
    const int st = stageAt(-vehicle().state().pos.z);
    if (st != m_stage) {
        m_stage = st;
        if (m_auto && st < kStages) resetBox();
    }
}

void RoadTestScene::beforeVehicleStep(ride::VehicleControls& c, double dt) {
    if (!m_auto) {
        vehicleMut().overrideSpeed(-1.0);
        return;
    }
    c = ride::VehicleControls{};  // 自动驾驶：键盘无效，车头不转
    const double target = stageSpeed(stageAt(-vehicle().state().pos.z + kLead));
    const double step = kRampAccel * dt;
    m_cmdSpeed = m_cmdSpeed < target ? std::min(target, m_cmdSpeed + step) : std::max(target, m_cmdSpeed - step);
    vehicleMut().overrideSpeed(m_cmdSpeed);
}

void RoadTestScene::writeMetrics(core::Metrics& m) const {
    RideFlatScene::writeMetrics(m);
    m_roadCols.write(m, vehicle().state(), boxScene());
    m.set(m_colStage, m_stage);
    m.set(m_colTarget, m_cmdSpeed * 3.6);
}

void RoadTestScene::render(const core::RenderContext& ctx, double alpha) {
    if (!m_glTried) {
        m_glTried = true;
        m_instShader.load("shaders/instanced.vert", "shaders/instanced.frag");
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        gfx::Mesh::cubeData(v, i);
        m_mesh.create(v, i);
    }
    RideFlatScene::render(ctx, alpha);
}

void RoadTestScene::drawWorld() {
    if (!m_instShader.loaded()) return;
    applyFrameUniforms(m_instShader);
    m_instShader.set("uOverrideAlpha", 0.0f);
    m_mesh.setInstances(m_instances);
    m_mesh.draw();
}

void RoadTestScene::drawPhoneContents() {
    const auto& s = vehicle().state();
    if (m_auto) {
        if (m_stage < kStages) ImGui::Text("第 %d 段  定速 %.0f km/h", m_stage + 1, stageSpeed(m_stage) * 3.6);
        else ImGui::Text("跑完了（R 重来）");
    } else {
        ImGui::Text("手动（road_test.auto = 0）");
    }
    static const char* kNames[] = {"平路", "减速带", "坑洼", "井盖", "人行道"};
    ImGui::Text("车轮下：%s", kNames[static_cast<int>(s.feature)]);
    ImGui::Text("车身起伏 %+.1f cm  俯仰 %+.2f°", s.pos.y * 100.0, s.pitch * 57.29577951308232);
    ImGui::Text("货架 %+.1f mm", s.shelfU * 1000.0);
    ImGui::Text("薯条最高 %.0f mm", boxScene().fries().topAboveTrayFloor() * 1000.0);
    RideFlatScene::drawPhoneContents();
}

void RoadTestScene::debugUI() {
    RideFlatScene::debugUI();
    ImGui::SeparatorText("road_test");
    ImGui::Text("段 %d / %d   自动驾驶 %s   定速 %.1f km/h", m_stage + 1, kStages, m_auto ? "开" : "关", m_cmdSpeed * 3.6);
    const auto& s = vehicle().state();
    ImGui::Text("前轮 %.1f cm%s   后轮 %.1f cm%s", s.roadF * 100.0, s.airF ? "（离地）" : "", s.roadR * 100.0,
                s.airR ? "（离地）" : "");
}

}  // namespace game
