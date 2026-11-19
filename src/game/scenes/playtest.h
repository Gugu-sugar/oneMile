#pragma once
#include "game/playtest_rounds.h"
#include "game/scenes/ride_flat.h"

namespace game {

// T009 试玩场景：骑行和箱内模拟完全沿用 ride_flat，只加一局的计分和给同学看的界面。
// 手机面板显示本局和历史成绩，骑行画面左上角显示按键说明。参数：playtest.*
class PlaytestScene : public RideFlatScene {
public:
    PlaytestScene();
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;

protected:
    const char* phoneTitle() const override { return "成绩"; }
    void drawPhoneContents() override;

private:
    RoundRules readRules() const;
    void drawKeyHelp() const;
    void drawBanner(int windowWidth, int windowHeight) const;

    RoundTracker m_rounds;
    struct Cols {
        int round = -1, time = -1, distance = -1, finished = -1, archived = -1;
    } m_playCols;
};

}  // namespace game
