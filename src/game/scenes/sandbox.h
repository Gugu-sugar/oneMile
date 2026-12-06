#pragma once
#include <deque>

#include "core/scene.h"
#include "gfx/postprocess.h"
#include "gfx/shader.h"
#include "gfx/sky.h"

namespace game {

// 测试夹具场景（D009）：一个俯视角的小球，W 加速、S/空格 刹车、A/D 转向、R 复位。
// 它不是游戏内容，只用来验证固定步长、录制回放、CSV、着色器热重载和调参；后面保留作调试用。
// 手感参数在 config/tuning.json 的 sandbox 组，背景颜色在 sky 组。
class SandboxScene : public core::Scene {
public:
    SandboxScene();
    ~SandboxScene() override;
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;
    void debugUI() override;

private:
    struct State {
        double x = 0, y = 0;    // 位置（米），y 轴朝屏幕上方
        double heading = 1.5707963267948966;  // 朝向（弧度），初始朝上
        double speed = 0;       // 速度（米/秒）
    };
    void reset();
    void drawSky();

    State m_prev, m_curr;       // 上一步、当前步：渲染时在二者之间插值
    long long m_steps = 0;
    int m_restarts = 0;
    std::deque<State> m_trail;  // 轨迹（每 6 步记一个点）
    int m_colX = -1, m_colY = -1, m_colHeading = -1, m_colSpeed = -1, m_colRestarts = -1;

    gfx::Sky m_sky;             // 背景渐变（项目的第一个着色器；T020 起和 ride_flat 共用 gfx::Sky，F001）
    gfx::PostProcess m_post;    // T019：天空输出线性 HDR，经过色调映射再上屏（和其他场景一致）
};

}  // namespace game
