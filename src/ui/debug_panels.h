#pragma once

namespace ui {

struct Layout;

// F1 调参面板：按组列出 tuning.json 的所有参数，拖动即时生效，「保存」写回文件，
// 被改过的项标记为人拍板（_owner: human）。
// sessionLocked = 正在录制或回放：这时改参数会让回放对不上，面板会给出提示。
void drawTuningPanel(bool* open, bool sessionLocked, const Layout* rideLayout);

}  // namespace ui
