#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "core/rng.h"
#include "game/order.h"
#include "game/police_fx.h"
#include "game/run.h"
#include "game/scenes/city.h"
#include "game/scoring.h"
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
    void drawPostOverlay(const ui::Rect& phone, int windowHeight) override;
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
    void drawRunTable() const;  // 一局结束：三单的小表（T027：仅非 runOn 时仍用旧实现）
    SessionRules readRules() const;
    NavParams readNavParams() const;
    bool inRing() const;
    void updateNav();
    void drawArrow(Turn t, float cx, float cy, float size) const;
    void drawCard(float x0, float y0, float x1, float y1) const;
    void drawSettlement(float x0, float y0, float x1, float y1) const;
    // T027 结算动画（在 fixedUpdate 推进，保证 CSV 确定性；在 drawPostOverlay 里叠小票）
    void resetSettleState();                  // 立即复位结算动画与箱内光照/视角
    void startCloseSettle();                  // Enter 下一单：启动反向合盖/缩回/上车收尾动画
    void skipSettleToEnd();                   // 按任意非 Enter/R 键直接跳到全开 + 完整小票
    void tickSettle(double dt);               // 推进结算动画状态机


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

    // T027 结算动画状态机
    // 阶段：0 骑行/等待  1 下车+掀盖+同步放大  2 小票逐行出现  3 等待 Enter/R  4 Enter 后反向合盖/缩回/上车
    int m_settlePhase = 0;
    double m_settleElapsed = 0.0;     // 本阶段已过的时间 s
    float m_settleProg = 0.0f;        // 当前下车开箱进度 ∈ [0,1]
    float m_settleT = 0.0f;           // 当前视口放大进度 ∈ [0,1]
    float m_settleCam = 0.0f;         // 当前结算相机过渡权重 ∈ [0,1]
    float m_settleLid = 0.0f;         // 当前箱盖开角（度）
    float m_settleOrbitDeg = 0.0f;    // 开箱展示时累计绕竖轴旋转角度（度）
    // 阶段 4 反向收尾的起始快照（即使玩家在阶段 1 中途按 Enter 也能无缝缩回）
    float m_closeStartProg = 0.0f, m_closeStartT = 0.0f, m_closeStartCam = 0.0f, m_closeStartLid = 0.0f;
    // 计分结果（每单结算时更新；m_runScore 在一局里随时保持累计总收入）
    OrderScore m_orderScore;
    RunScore m_runScore;
    int m_settledOrderItems = 0;     // 刚结算那一单的餐品位掩码（小票抬头显示用）
    std::string m_reviewText;        // 本单的顾客评语（pickReview 生成，回放可复现）
    ReviewTable m_reviews;           // 评语表（从 config/reviews.json 加载，构造时一次）
    std::uint64_t m_sceneSeed = 0;   // 场景种子（评语抽选的随机流种子，回放文件头决定）
    int m_reviewTierIdx = -1;        // 评语档位内的条目号（CSV score.review 用）
    int m_reviewTier = -1;           // 评语档位编号（ReviewTier，CSV score.review 用）
    // T027 CSV 新列
    struct SettleCols {
        int scoreIncome = -1, scoreStars = -1, scoreReview = -1;
        int runTotal = -1, runTitle = -1;
        int settleOpen = -1;
    } m_settleCols;

    // GL（第一次 drawWorld 时创建）
    bool m_glTried = false;
    gfx::Shader m_shader;
    gfx::InstancedMesh m_ringMesh, m_beamMesh;
};

}  // namespace game
