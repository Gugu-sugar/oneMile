#pragma once
#include <vector>

#include "game/road_fx.h"
#include "game/scenes/ride_flat.h"
#include "gfx/instancing.h"
#include "gfx/shader.h"
#include "ride/road_surface.h"

namespace game {

// T012 测试跑道：一条笔直的路（从原点往 -Z），专门用来量「过减速带、坑洼、马路牙子时箱子里发生了什么」。
//
// 跑道分 4 段，车速依次是 10、20、30、40 km/h。每段长 kStageLen，段内（离段起点的距离）：
//   45 m 减速带 → 70 m 井盖 → 95 m 坑洼（都压在车轮的路线上）→ 120 m 上人行道 → 130 m 下人行道
// road_test.auto = 1（默认）时自动驾驶：W/S/A/D 无效；每段开始时把箱子复位（汤加满、薯条重新撒好），
// 下一段的车速在上一段最后 20 m 里以 2 m/s² 渐变好，所以过事件时车速恒定、纵向加速度为 0，
// 测到的只有路面的影响。跑完 4 段自动停车。
// road_test.auto = 0：自己骑（试手感），不自动复位箱子。
// 路面事件的尺寸读 city.bump_h 等（和城市同一组参数），坑洼取城市范围的中间值。
class RoadTestScene : public RideFlatScene {
public:
    RoadTestScene();
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;
    void debugUI() override;

    static constexpr double kStageLen = 155.0;
    static constexpr int kStages = 4;

protected:
    const ride::RoadSurface* road() const override { return &m_road; }
    void beforeVehicleStep(ride::VehicleControls& c, double dt) override;
    void drawWorld() override;
    const char* phoneTitle() const override { return "测试跑道"; }
    void drawPhoneContents() override;

private:
    void rebuild(const ride::RoadParams& p);
    int stageAt(double dist) const;

    ride::RoadParams m_params;
    ride::RoadSurface m_road;
    std::vector<gfx::InstanceData> m_instances;  // 人行道 + 路面事件
    int m_stage = 0;             // 车现在在第几段（0..3；4 = 跑完了）
    double m_cmdSpeed = 0;       // 自动驾驶给的车速 m/s（渐变）
    bool m_auto = true;

    bool m_glTried = false;
    gfx::Shader m_instShader;
    gfx::InstancedMesh m_mesh;

    RoadMetrics m_roadCols;
    int m_colStage = -1, m_colTarget = -1;
};

}  // namespace game
