#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "core/rng.h"
#include "game/order.h"
#include "game/police_fx.h"
#include "game/run.h"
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
    // T026 一局三单（run.enabled = 1）：R 还原本单开始时的箱子快照；路况按第几单加码
    void resetBoxForRestart() override;
    void adjustClutter(ride::ClutterParams& p) const override;
    void adjustSwarm(ride::SwarmParams& p) const override;

private:
    void rebuildNetwork();                      // 城市变了（F1 改了城市参数）→ 重建路网和候选点
    // T026：开单时箱子怎么办。Fresh = 满箱复原（新一局 / run.enabled = 0 时整箱复原）；Keep = 接着上一单的箱子；
    // Restore = 还原本单开始时的快照（R）
    enum class BoxStart { Fresh, Keep, Restore };
    void beginOrder(const OrderPlan& plan, BoxStart box = BoxStart::Fresh);  // 换上一单的路线，车放到起点
    OrderParams readOrderParams(int order = 0) const;  // T026：order = 1..3 时时限系数取难度表（一局开着时）
    RunTable readRunTable() const;
    FoodFractions foodFractions() const;
    void drawRunTable() const;  // 一局结束：三单的小表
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
    // T026 一局三单
    bool m_runOn = false;  // run.enabled（开局时读）
    Run m_run;
    BoxStart m_boxStart = BoxStart::Fresh;
    std::shared_ptr<const box::BoxScene::Snapshot> m_boxSnap;  // 本单开始时的箱子
    int m_fines = 0;  // 本单交警罚款次数
    // T026 交警（第 3 单）：本单的交警路口、罚款提示、模型
    core::Pcg32 m_policeRng;           // 订单随机流的独立子流（每单开始时挑路口）
    std::vector<PolicePost> m_police;
    int m_redRunSeen = 0;              // 看到过的闯红灯次数（RedRunDetector 的计数涨了就是这一步闯了）
    double m_fineFlash = 0.0;          // 罚款提示还要显示多久 s
    double m_policeNear = -1.0;        // 沿路线到最近一个交警路口 m（没有为 −1）
    PoliceModel m_policeModel;
    gfx::InstancedMesh m_policeMesh;
    void pickPolice();
    void drawPolice();
    struct RunCols {
        int order = -1, items = -1, phase = -1, canceled = -1, policeCount = -1, fines = -1, policeNear = -1;
    } m_runCols;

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
