#include "ui/debug_panels.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <string>

#include "core/tuning.h"
#include "ui/layout.h"

namespace ui {
namespace {

struct Control {
    const char* key;
    const char* label;
    const char* format;
    double scale = 1.0;
};

constexpr Control kLayout[] = {
    {"layout.right_frac", "右栏宽度", "%.1f %%", 100.0},
    {"layout.phone_frac", "手机高度", "%.1f %%", 100.0},
    {"layout.gap", "窗间距", "%.0f px"},
};
constexpr Control kCamera[] = {
    {"cam.distance", "车后距离", "%.2f m"},
    {"cam.height", "镜头高度", "%.2f m"},
    {"cam.look_ahead", "向前看", "%.2f m"},
    {"cam.look_height", "注视高度", "%.2f m"},
    {"cam.fov", "垂直视角", "%.1f°"},
};
constexpr Control kSmoothing[] = {
    {"cam.yaw_tau", "转向缓冲", "%.3f s"},
    {"cam.height_tau", "起伏缓冲", "%.3f s"},
};

void changeValue(const char* key, double value) {
    auto& t = core::Tuning::instance();
    auto& e = t.entries().at(key);
    value = std::clamp(value, e.min, e.max);
    if (value == e.value[0]) return;
    e.value[0] = value;
    if (value == e.savedValue[0]) t.revertEdit(key);
    else t.markEdited(key);
}

void slider(const Control& control) {
    auto& t = core::Tuning::instance();
    const auto& e = t.entries().at(control.key);
    const bool locked = t.overrides().contains(control.key);
    double val = t.f(control.key) * control.scale;
    const double lo = e.min * control.scale, hi = e.max * control.scale;
    ImGui::PushID(control.key);
    ImGui::AlignTextToFramePadding();
    ImGui::Text("%s%s", control.label, locked ? " 锁" : (e.editedInPanel ? " *" : ""));
    ImGui::SameLine(104.0f);
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::BeginDisabled(locked);
    if (ImGui::SliderScalar("##value", ImGuiDataType_Double, &val, &lo, &hi, control.format,
                            ImGuiSliderFlags_AlwaysClamp))
        changeValue(control.key, val / control.scale);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s\n%s%s", e.desc.c_str(), control.key, locked ? "  (--set 临时覆盖)" : "");
    ImGui::PopID();
}

// 命中区独立于视觉缝宽。按下时记录比例，再用总位移换算，避免取整误差逐帧积累。
void divider(bool vertical, float start, float end, float pos, float span, const char* key) {
    auto& t = core::Tuning::instance();
    if (span <= 0 || end <= start || t.overrides().contains(key)) return;
    constexpr float half = 6.0f;
    const ImVec2 origin = vertical ? ImVec2(pos - half, start) : ImVec2(start, pos - half);
    const ImVec2 size = vertical ? ImVec2(2 * half, end - start) : ImVec2(end - start, 2 * half);
    ImGui::SetNextWindowPos(origin);
    ImGui::SetNextWindowSize(size);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    constexpr auto flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBackground |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav |
        ImGuiWindowFlags_NoBringToFrontOnFocus;
    if (ImGui::Begin(vertical ? "##widthGrip" : "##heightGrip", nullptr, flags)) {
        ImGui::InvisibleButton("##grip", size);
        auto* state = ImGui::GetStateStorage();
        if (ImGui::IsItemActivated()) state->SetFloat(1, static_cast<float>(t.f(key)));
        const bool active = ImGui::IsItemActive();
        const bool highlight = active || ImGui::IsItemHovered();
        if (highlight) ImGui::SetMouseCursor(vertical ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
        if (active && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 1.0f)) {
            const auto delta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0.0f);
            const double v = state->GetFloat(1) + (vertical ? -delta.x : delta.y) / span;
            changeValue(key, std::round(v * 10000.0) / 10000.0);
        }
        const float mid = (start + end) * 0.5f;
        const float radius = highlight ? (end - start) * 0.5f : std::min(36.0f, (end - start) * 0.5f);
        auto point = [&](float along) { return vertical ? ImVec2(pos, along) : ImVec2(along, pos); };
        ImGui::GetWindowDrawList()->AddLine(point(mid - radius), point(mid + radius),
            highlight ? IM_COL32(255, 209, 78, 255) : IM_COL32(252, 213, 111, 220), 4.0f);
    }
    ImGui::End();
    ImGui::PopStyleVar(3);
}

void drawFraming(const Layout& l) {
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const auto& r = l.ride;
    const auto& p = l.phone;
    const auto& b = l.box;
    if (r.empty() || b.empty() || p.empty() || scale.x <= 0 || scale.y <= 0) return;
    const float w = (p.x + p.w) / scale.x, h = r.h / scale.y;
    const float x = (r.w + p.x) * 0.5f / scale.x;
    const float y = (p.h + r.h - b.h) * 0.5f / scale.y;
    auto* state = ImGui::GetStateStorage();
    const auto id = ImGui::GetID("guide");
    bool guide = state->GetBool(id, true);
    if (ImGui::Checkbox("左窗中线", &guide)) state->SetBool(id, guide);
    ImGui::SameLine();
    ImGui::TextDisabled("拖动金色分隔线调整比例");
    if (guide) {
        const float center = r.w * 0.5f / scale.x;
        auto* lines = ImGui::GetBackgroundDrawList();
        for (float top = 0; top < h; top += 18.0f) {
            lines->AddLine({center, top}, {center, top + 9}, IM_COL32(0, 0, 0, 110), 3);
            lines->AddLine({center, top}, {center, top + 9}, IM_COL32(255, 232, 150, 220));
        }
    }
    divider(true, 0, h, x, w, kLayout[0].key);
    divider(false, x + 6, w, y, h, kLayout[1].key);
    ImGui::SeparatorText("三窗布局");
    ImGui::TextDisabled("骑行 %d×%d   手机 %d×%d   箱 %d×%d", r.w, r.h, p.w, p.h, b.w, b.h);
    for (const auto& s : kLayout) slider(s);
    ImGui::SeparatorText("跟拍相机");
    for (const auto& s : kCamera) slider(s);
    if (ImGui::TreeNode("跟随平滑度")) {
        for (const auto& s : kSmoothing) slider(s);
        ImGui::TreePop();
    }
    ImGui::TextDisabled("Ctrl + 单击滑条可输入数值");
    if (ImGui::Button("恢复已存构图")) {
        auto& t = core::Tuning::instance();
        for (const auto& s : kLayout) t.revertEdit(s.key);
        for (const auto& s : kCamera) t.revertEdit(s.key);
        for (const auto& s : kSmoothing) t.revertEdit(s.key);
    }
    ImGui::SameLine();
    ImGui::TextDisabled("只撤销本页未保存的调整");
}

void drawAll(core::Tuning& tuning) {
    ImGui::TextDisabled("哈希 %s    [人] 为已保存的手调值", tuning.hash().substr(0, 8).c_str());
    ImGui::Separator();

    std::string currentGroup;
    bool groupOpen = false;
    for (auto& [key, e] : tuning.entries()) {
        const auto dot = key.find('.');
        const std::string group = key.substr(0, dot), name = key.substr(dot + 1);
        if (group != currentGroup) {
            currentGroup = group;
            groupOpen = ImGui::CollapsingHeader(group.c_str(), ImGuiTreeNodeFlags_DefaultOpen);
        }
        if (!groupOpen) continue;

        ImGui::PushID(key.c_str());
        const std::string label = (e.humanOwned ? "[人] " : "") + name + (e.editedInPanel ? " *" : "");
        bool changed = false;
        if (e.type == core::Tuning::Type::Color) {
            float c[3] = {static_cast<float>(e.value[0]), static_cast<float>(e.value[1]), static_cast<float>(e.value[2])};
            if (ImGui::ColorEdit3(label.c_str(), c)) {
                for (int i = 0; i < 3; ++i) e.value[i] = c[i];
                changed = true;
            }
        } else {
            // 用 double 滑条：避免 float 往返把 3.0 变成 3.0000001，破坏「默认值 → 结果逐位相同」
            double v = e.value[0];
            if (ImGui::SliderScalar(label.c_str(), ImGuiDataType_Double, &v, &e.min, &e.max, "%.3f")) {
                e.value[0] = v;
                changed = true;
            }
        }
        if (changed) tuning.markEdited(key);
        if (ImGui::IsItemHovered() && !e.desc.empty()) ImGui::SetTooltip("%s\n键：%s", e.desc.c_str(), key.c_str());
        ImGui::PopID();
    }
}

}  // namespace

void drawTuningPanel(bool* open, bool sessionLocked, const Layout* rideLayout) {
    if (!*open) return;
    auto& tuning = core::Tuning::instance();
    const auto display = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(rideLayout ? ImVec2(12, 62) : ImVec2(display.x - 440, 12), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(392, std::min(544.0f, display.y - 80)), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSizeConstraints({300, 140}, {std::max(300.0f, display.x), std::max(140.0f, display.y)});
    if (!ImGui::Begin("调参面板 (F1)", open)) {
        ImGui::End();
        return;
    }
    auto* state = ImGui::GetStateStorage();
    const ImGuiID status = ImGui::GetID("saveStatus");
    if (ImGui::Button(tuning.dirty() ? "保存全部 *" : "保存全部"))
        state->SetInt(status, tuning.save() ? 1 : -1);
    ImGui::SameLine();
    if (ImGui::Button("从文件重载")) state->SetInt(status, tuning.reload() ? 2 : -1);
    ImGui::SameLine();
    const int result = state->GetInt(status);
    if (result < 0) ImGui::TextColored({1, .4f, .3f, 1}, "失败，查看日志");
    else if (tuning.dirty()) ImGui::TextColored({1, .8f, .3f, 1}, "未保存");
    else ImGui::TextDisabled("%s", result == 1 ? "已保存" : result == 2 ? "已重载" : "F1 收起");
    if (sessionLocked) ImGui::TextColored({1, .6f, .2f, 1}, "录制/回放中，调参会改变回放条件");
    if (rideLayout && ImGui::BeginTabBar("##tuningTabs")) {
        if (ImGui::BeginTabItem("骑行构图")) {
            drawFraming(*rideLayout);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("全部参数")) {
            drawAll(tuning);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    } else if (!rideLayout) {
        drawAll(tuning);
    }
    ImGui::End();
}

}  // namespace ui
