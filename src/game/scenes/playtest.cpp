#include "game/scenes/playtest.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/metrics.h"
#include "core/tuning.h"

namespace game {
namespace {

constexpr int kVisibleHistory = 5;  // 手机面板最多列出最近几局
constexpr double kKmhToMs = 1.0 / 3.6;

const ImVec4 kGood(0.45f, 0.90f, 0.50f, 1.0f);
const ImVec4 kWarn(1.00f, 0.70f, 0.25f, 1.0f);

const char* resultLabel(const RoundResult& r) {
    if (!r.finished) return "未完成";
    return r.onTime ? "完成" : "超时";
}

}  // namespace

PlaytestScene::PlaytestScene() {
    auto& t = core::Tuning::instance();
    const RoundRules d;
    t.def("playtest.distance_m", d.targetDistance, 50.0, 2000.0, "试玩：一局要骑满的里程 m");
    t.def("playtest.target_s", d.targetTime, 10.0, 300.0, "试玩：一局的目标用时 s（超过只标记超时，不扣分）");
    t.def("playtest.stop_kmh", d.stopSpeed / kKmhToMs, 0.1, 5.0, "试玩：车速低于它算停稳 km/h，高于它才开始计时");
}

RoundRules PlaytestScene::readRules() const {
    const auto& t = core::Tuning::instance();
    RoundRules r;
    r.targetDistance = t.f("playtest.distance_m");
    r.targetTime = t.f("playtest.target_s");
    r.stopSpeed = t.f("playtest.stop_kmh") * kKmhToMs;
    return r;
}

void PlaytestScene::registerMetrics(core::Metrics& m) {
    RideFlatScene::registerMetrics(m);
    m_playCols.round = m.column("playtest.round");
    m_playCols.time = m.column("playtest.time_s");
    m_playCols.distance = m.column("playtest.distance_m");
    m_playCols.finished = m.column("playtest.finished");
    m_playCols.archived = m.column("playtest.archived");
}

void PlaytestScene::fixedUpdate(const core::InputState& input, double dt) {
    // 先归档再复位：RideFlatScene 处理 R 时会把汤和薯条复原
    if (input.wasPressed(core::Key::Restart)) m_rounds.restart();
    RideFlatScene::fixedUpdate(input, dt);
    m_rounds.step(readRules(), RoundSample{rideState().speed, boxScene().soupFraction(), boxScene().fries().fraction()},
                  dt);
}

void PlaytestScene::writeMetrics(core::Metrics& m) const {
    RideFlatScene::writeMetrics(m);
    const RoundResult& r = m_rounds.current();
    m.set(m_playCols.round, r.index);
    m.set(m_playCols.time, r.time);
    m.set(m_playCols.distance, r.distance);
    m.set(m_playCols.finished, r.finished ? 1.0 : 0.0);
    m.set(m_playCols.archived, static_cast<double>(m_rounds.history().size()));
}

void PlaytestScene::render(const core::RenderContext& ctx, double alpha) {
    RideFlatScene::render(ctx, alpha);
    drawKeyHelp();
    drawBanner(ctx.width, ctx.height);
}

void PlaytestScene::drawPhoneContents() {
    const RoundRules rules = readRules();
    const RoundResult& r = m_rounds.current();

    ImGui::Text("第 %d 局", r.index);
    ImGui::SameLine();
    ImGui::TextDisabled("骑满 %.0f m 并停稳，目标 %.0f 秒", rules.targetDistance, rules.targetTime);
    const float progress = static_cast<float>(std::clamp(r.distance / rules.targetDistance, 0.0, 1.0));
    char label[32];
    std::snprintf(label, sizeof(label), "%.0f / %.0f m", std::min(r.distance, rules.targetDistance),
                  rules.targetDistance);
    ImGui::ProgressBar(progress, ImVec2(-1.0f, 0.0f), label);

    if (r.time > rules.targetTime) ImGui::TextColored(kWarn, "用时 %.1f 秒（超时）", r.time);
    else ImGui::Text("用时 %.1f 秒", r.time);
    ImGui::SameLine(0.0f, 24.0f);
    ImGui::Text("车速 %.0f km/h", std::abs(rideState().speed) * 3.6);
    // 完成后显示锁定的成绩：停车后汤还在晃，实时数值可能和结算横幅对不上
    ImGui::Text("汤 %.0f%%", (r.finished ? r.soup : boxScene().soupFraction()) * 100.0);
    ImGui::SameLine(0.0f, 24.0f);
    ImGui::Text("薯条 %.0f%%", (r.finished ? r.fries : boxScene().fries().fraction()) * 100.0);

    ImGui::Separator();
    const auto& history = m_rounds.history();
    if (history.empty()) {
        ImGui::TextDisabled("完成的成绩会列在这里");
        return;
    }
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg;
    if (!ImGui::BeginTable("rounds", 5, flags)) return;
    for (const char* h : {"局", "用时", "汤", "薯条", "结果"}) ImGui::TableSetupColumn(h);
    ImGui::TableHeadersRow();
    const size_t first = history.size() > kVisibleHistory ? history.size() - kVisibleHistory : 0;
    for (size_t i = first; i < history.size(); ++i) {
        const RoundResult& h = history[i];
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("%d", h.index);
        ImGui::TableNextColumn();
        ImGui::Text("%.1fs", h.time);
        ImGui::TableNextColumn();
        ImGui::Text("%.0f%%", h.soup * 100.0);
        ImGui::TableNextColumn();
        ImGui::Text("%.0f%%", h.fries * 100.0);
        ImGui::TableNextColumn();
        ImGui::TextColored(h.finished && h.onTime ? kGood : kWarn, "%s", resultLabel(h));
    }
    ImGui::EndTable();
}

void PlaytestScene::drawKeyHelp() const {
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                   ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoSavedSettings |
                                   ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
    ImGui::SetNextWindowPos(ImVec2(12.0f, 12.0f));
    ImGui::SetNextWindowBgAlpha(0.6f);
    ImGui::Begin("按键说明", nullptr, flags);
    ImGui::TextUnformatted("W 加速    S 轻刹    空格 急刹");
    ImGui::TextUnformatted("A / D 压车转向");
    ImGui::TextUnformatted("R 下一局");
    ImGui::End();
}

void PlaytestScene::drawBanner(int windowWidth, int windowHeight) const {
    const RoundResult& r = m_rounds.current();
    const bool waiting = !m_rounds.started();
    if (!waiting && !r.finished) return;

    const ImGuiIO& io = ImGui::GetIO();
    const float sx = io.DisplayFramebufferScale.x > 0 ? io.DisplayFramebufferScale.x : 1.0f;
    const float sy = io.DisplayFramebufferScale.y > 0 ? io.DisplayFramebufferScale.y : 1.0f;
    // 横幅放在骑行画面（左栏）的水平中央
    const double rightFrac = core::Tuning::instance().f("layout.right_frac");
    const ImVec2 pos(static_cast<float>(windowWidth * (1.0 - rightFrac) * 0.5) / sx,
                     static_cast<float>(windowHeight) * 0.18f / sy);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                   ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoSavedSettings |
                                   ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
    ImGui::SetNextWindowPos(pos, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowBgAlpha(0.75f);
    ImGui::Begin("提示", nullptr, flags);
    if (r.finished) {
        ImGui::TextColored(r.onTime ? kGood : kWarn, "%s！用时 %.1f 秒，汤剩 %.0f%%，薯条剩 %.0f%%",
                           r.onTime ? "本局完成" : "完成但超时", r.time, r.soup * 100.0, r.fries * 100.0);
        ImGui::TextUnformatted("按 R 开始下一局");
    } else {
        ImGui::TextUnformatted("按 W 出发，车动起来才开始计时");
    }
    ImGui::End();
}

}  // namespace game
