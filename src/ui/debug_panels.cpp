#include "ui/debug_panels.h"

#include <imgui.h>

#include <string>

#include "core/tuning.h"

namespace ui {

void drawTuningPanel(bool* open, bool sessionLocked) {
    if (!*open) return;
    auto& tuning = core::Tuning::instance();

    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 440, 12), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(420, 480), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("调参面板 (F1)", open)) {
        ImGui::End();
        return;
    }

    if (ImGui::Button(tuning.dirty() ? "保存到文件 *" : "保存到文件")) tuning.save();
    ImGui::SameLine();
    if (ImGui::Button("从文件重载")) tuning.reload();
    ImGui::SameLine();
    ImGui::TextDisabled("哈希 %s", tuning.hash().substr(0, 8).c_str());
    ImGui::TextDisabled("[人] = 你保存过的数值，模型不会擅自改动");
    if (sessionLocked)
        ImGui::TextColored(ImVec4(1, 0.6f, 0.2f, 1), "正在录制/回放：现在改参数，回放结果会对不上");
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
    ImGui::End();
}

}  // namespace ui
