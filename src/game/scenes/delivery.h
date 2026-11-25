#pragma once
#include <cstdint>
#include <vector>

#include "game/order.h"
#include "game/scenes/city.h"
#include "game/session.h"
#include "gfx/instancing.h"
#include "gfx/shader.h"

namespace game {

// T013 一单闭环：城市（含碰撞、路面）+ 订单 + 导航 + 光圈 + 结算数字。
//   开局：订单卡片 3 秒（车被按住），之后计时；手机面板上的箭头带路；
//   骑进目的地光圈、停稳 0.5 秒 → 结算（用时、完好度）；R 重来这一单，Enter 下一单（从当前位置出发）。
// 起点和目的地用城市种子的独立随机数流抽（D055），回放能复现。参数：order.*
class DeliveryScene : public CityScene {
public:
    explicit DeliveryScene(std::uint64_t seed);
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void debugUI() override;

    const Session& session() const { return m_session; }
    const OrderPlan& plan() const { return m_plan; }
    const NavInfo& nav() const { return m_nav; }

protected:
    const char* phoneTitle() const override { return "外卖"; }
    void drawPhoneContents() override;
    void drawWorld() override;
    void drawRideHud(const ui::Rect& r, int windowHeight, double alpha) override;
    void beforeVehicleStep(ride::VehicleControls& c, double dt) override;

private:
    void rebuildNetwork();                      // 城市变了（F1 改了城市参数）→ 重建路网和候选点
    void beginOrder(const OrderPlan& plan);     // 换上一单的路线，车放到起点
    OrderParams readOrderParams() const;
    SessionRules readRules() const;
    NavParams readNavParams() const;
    bool inRing() const;
    void updateNav();
    void drawArrow(Turn t, float cx, float cy, float size) const;
    void drawCard(float x0, float y0, float x1, float y1) const;
    void drawSettlement(float x0, float y0, float x1, float y1) const;

    std::uint64_t m_layoutHash = 0;
    RoadGraph m_graph;
    std::vector<OrderSpot> m_spots;
    OrderPicker m_picker;
    OrderPlan m_plan;
    DistanceField m_field;
    NavInfo m_nav;
    Session m_session;
    int m_orderIndex = 0;
    double m_startY = 0.0;  // 下一单的起点高度（车停在人行道上时不是 0）

    struct Cols {
        int index = -1, phase = -1, time = -1, limit = -1, route = -1, remain = -1, inRing = -1, hold = -1,
            integrity = -1, turn = -1, turnDist = -1, destX = -1, destZ = -1;
    } m_ordCols;

    // GL（第一次 drawWorld 时创建）
    bool m_glTried = false;
    gfx::Shader m_shader;
    gfx::InstancedMesh m_ringMesh, m_beamMesh;
};

}  // namespace game
