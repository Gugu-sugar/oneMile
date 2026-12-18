#pragma once
#include <functional>
#include "box/box_scene.h"
#include "game/rider_rig.h"
#include "game/character_mesh.h"
#include "game/box_shell.h"
#include "core/scene.h"
#include "gfx/camera.h"
#include "gfx/ibl.h"
#include "gfx/mesh.h"
#include "gfx/postprocess.h"
#include "gfx/shader.h"
#include "gfx/shadow.h"
#include "gfx/sky.h"
#include "ride/vehicle.h"
#include "ui/layout.h"

namespace game {

// T003：平地上骑方块车。W 油门、S 轻刹、空格 急刹、A/D 转向、R 复位。
// 第三人称跟随相机（不随车身倾斜，所以能看到车倒向弯内）；Lambert 光照 + 程序化网格地面。
// 参数：ride.*（车辆）、cam.*（相机）、light.* / ground.* / fog.*（画面）、sky.*（背景）。
// T004 起画面分三栏（D012）：左 骑行；右上 手机面板（占位）；右下 保温箱（box::BoxScene，接收车的 BoxInput）。
// 布局参数 layout.*。
class RideFlatScene : public core::Scene {
public:
    RideFlatScene();
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;
    void debugUI() override;
    const ui::Layout* rideLayout() const override { return m_settling ? nullptr : &m_rideLayout; }

protected:
    // T009：试玩场景读车和箱子的状态，并替换手机面板里的内容
    const ride::Vehicle::State& rideState() const { return m_curr; }
    const box::BoxScene& boxScene() const { return m_box; }
    box::BoxScene& boxSceneMut() { return m_box; }  // T026：delivery 改清单、拿走东西、存快照
    // T026：R（以及 restartRide）时箱子怎么复原。默认整箱复原；delivery 的一局三单改成还原本单开始时的快照
    virtual void resetBoxForRestart() { m_box.reset(); }
    virtual const char* phoneTitle() const { return "手机（占位）"; }
    virtual void drawPhoneContents();
    virtual bool usesPhoneApp() const { return false; }  // T028：delivery 使用完整自绘手机，测试场景沿用原面板

    // T010：城市场景在骑行画面里加东西用的钩子。画面顺序：天空 → adjustView → drawGround → drawWorld → 车。
    struct ViewFrame {
        glm::mat4 rideViewProj{1.0f};  // 骑行相机的 proj · view（主 pass 的视锥剔除按它算，调试视图也不换）
        glm::mat4 viewProj{1.0f};      // 这一帧实际用来画的 proj · view（调试视图可以换掉）
        glm::vec3 eye{0.0f};           // 实际相机位置（雾按它算距离）
        glm::vec3 rideEye{0.0f};       // 骑行相机的位置（T018：LOD 选档永远按它算，和 rideViewProj 一样不被调试视图换掉）
        glm::vec3 lightDir{0.0f, 1.0f, 0.0f};
        float fogDensity = 0.0f;
        // T021 阴影：同一套 drawWorld 画两遍。第一遍 shadowPass = true，viewProj 换成光的正交投影、只写深度；
        // 剔除改按 cullViewProj（主 pass = rideViewProj，阴影 pass = 光的视锥：相机背后的高楼也要投影进画面）
        bool shadowPass = false;
        glm::mat4 cullViewProj{1.0f};
        gfx::ShadowUniforms shadow;  // 主 pass 里各着色器采样阴影图用的参数
    };
    // 画之前改相机（默认不改）：俯视调试视图在这里换 viewProj / eye / 雾
    virtual void adjustView(ViewFrame&, float /*aspect*/) {}
    // 地面（默认：y = 0 处一块 2 km 的网格平面）
    virtual void drawGround() { drawGroundPlane(0.0f); }
    // 车以外的世界物体（默认没有）
    virtual void drawWorld() {}
    // T011：这一步要检查碰撞的障碍物（默认没有，旧场景不做碰撞）
    virtual const std::vector<ride::Aabb2>* obstacles() const { return nullptr; }
    // T016：这一步会动、有质量的障碍物（汽车）。默认没有，旧场景逐位不变（D061 批准的范围外改动）
    virtual const std::vector<ride::MovingObb>* movers() const { return nullptr; }
    // T017：会被玩家撞开的刚体（占道杂物），可写。默认没有，旧场景逐位不变（D066 批准的范围外改动）
    virtual ride::DynBodies* dynBodies() { return nullptr; }
    // T011：相机避墙。from 是车上的一点，eye 是想放相机的位置；返回实际放相机的位置（默认原样）
    virtual glm::vec3 clipCamera(const glm::vec3& /*from*/, const glm::vec3& eye) const { return eye; }
    // T012：路面高度（默认没有：平地，不做悬挂和货架弹簧，旧场景逐位不变）
    virtual const ride::RoadSurface* road() const { return nullptr; }
    // T012：车辆步之前改操作（默认不改）。测试跑道用它自动驾驶
    virtual void beforeVehicleStep(ride::VehicleControls& /*c*/, double /*dt*/) {}
    const ride::Vehicle& vehicle() const { return m_vehicle; }
    ride::Vehicle& vehicleMut() { return m_vehicle; }
    void resetBox() { m_box.reset(); }  // T012：测试跑道每段开始前把箱子复位
    // T013：本单起点。R（reset）把车放回这里；旧场景从不设置，默认原点、航向 0，行为不变
    void setStartPose(const glm::dvec3& pos, double heading) { m_startPos = pos; m_startHeading = heading; }
    void restartRide() { reset(); }  // 车回起点、箱子复原（和按 R 一样，但不计入 ride.restarts）
    // T013（D047）：骑行画面上的车速、汤余量条和四周泛红。只是画面，不进模拟
    virtual void drawRideHud(const ui::Rect& r, int windowHeight, double alpha);
    // 把帧缓冲像素的矩形换成 ImGui 坐标（左上原点、逻辑像素）
    static void rectToImGui(const ui::Rect& r, int windowHeight, float& x0, float& y0, float& x1, float& y1);
    void drawGroundPlane(float y);
    // 给着色器设好这一帧的 uViewProj、光照和雾（会先 use()）
    void applyFrameUniforms(gfx::Shader& sh) const;
    const ViewFrame& viewFrame() const { return m_frame; }

private:
    void reset();
    ride::VehicleParams readParams() const;
    void initGL();
    // T020：天空盒（ibl.enabled = 1）或 T019 的屏幕渐变；相机定好之后画
    void drawSky();
    // T020：天空参数变了就重烘天空盒和 IBL（会换帧缓冲，结束后回到 HDR 画布）；设好 m_iblU
    void updateSkyAndIbl();
    // T020：一排测试球（ibl.test_spheres），看粗糙度 0 → 1 的反射
    void drawTestSpheres(const glm::vec3& carPos, const glm::vec3& camFwd);
    void drawRide(const ui::Rect& r, double alpha);
    // 玩家（骑手 + 电瓶车 + 保温箱外壳），阴影 pass 和主 pass 各画一遍
    void drawPlayer(const ride::Vehicle::State& s, double alpha, const std::function<void()>& contents = {});
    ride::Vehicle::State m_renderState{};
    // T021：以玩家前方为中心算太阳的正交投影，画阴影图；结束后回到 HDR 画布
    void renderShadowMap(const glm::vec3& carPos, const glm::vec3& camFwd, const ride::Vehicle::State& s, double alpha);
    void drawPhonePanel(const ui::Rect& r, int windowHeight);

    ride::Vehicle m_vehicle;
    box::BoxScene m_box;  // 保温箱内部（右下格）
    ride::Vehicle::State m_prev, m_curr;  // 渲染插值用
    double m_camYawPrev = 0, m_camYaw = 0;  // 相机航向（低通追随车头），也做插值
    double m_camYPrev = 0, m_camY = 0;      // T012：相机跟随的车身高度（低通，车颠的时候画面不抖）
    int m_restarts = 0;
    glm::dvec3 m_startPos{0.0};  // T013 本单起点
    double m_startHeading = 0.0;
    double m_restGap = -1.0;     // T013：复位后第一步记下的静止余量 m（余量条的满格）

    // T027 结算动画（派生类控制）
    bool m_settling = false;          // 是否进入结算动画（切换 poseSettle、车体回正）
    float m_lidAngleDeg = 0.0f;       // 箱盖开角（度），0 = 盖着，110 = 完全掀开
    float m_settleProgress = 0.0f;    // 下车开箱动画进度 ∈ [0,1]，驱动 poseSettle
    float m_settleCamBlend = 0.0f;    // 骑行相机向侧后方结算机位平滑过渡的权重 ∈ [0,1]
    float m_settleZoomT = 0.0f;       // 三窗之间平滑过渡的进度 ∈ [0,1]

protected:
    // 派生类（DeliveryScene）在结算动画里调用
    void setSettling(bool on) { m_settling = on; }
    void setLidAngle(float deg) { m_lidAngleDeg = deg; }
    void setSettleProgress(float p) { m_settleProgress = p; }
    void setSettleCamBlend(float b) { m_settleCamBlend = std::clamp(b, 0.0f, 1.0f); }
    void setSettleZoomT(float t) { m_settleZoomT = std::clamp(t, 0.0f, 1.0f); }
    bool isSettling() const { return m_settling; }

    // CSV 列号
    struct Cols {
        int x = -1, z = -1, heading = -1, speed = -1, kmh = -1, throttle = -1, brakeL = -1, brakeH = -1, steer = -1,
            leanDeg = -1, longAccel = -1, ax = -1, ay = -1, az = -1, wx = -1, wy = -1, wz = -1, alx = -1, aly = -1,
            alz = -1, tiltDeg = -1, gx = -1, gy = -1, gz = -1, restarts = -1,
            leanRate = -1, curvature = -1, foot = -1, footCount = -1, impulse = -1;  // T003b
    } m_cols;

    // GL 资源（第一次 render 时创建）
    bool m_glTried = false;
    gfx::Shader m_lambert, m_ground, m_shellFoil;
    gfx::Sky m_sky;           // T020：天空盒 + 旧的屏幕渐变（F001：和 sandbox 共用）
    gfx::Ibl m_ibl;           // T020：城市的 IBL（从天空烘出来）
    gfx::IblUniforms m_iblU;  // 这一帧各着色器的 IBL 参数
    gfx::Mesh m_sphere;       // T020 测试球
    gfx::PostProcess m_post;  // T019：骑行格先画进 HDR 画布，再色调映射到左格
    gfx::ShadowMap m_shadowMap;  // T021：太阳的阴影图（shadow.size²）
    gfx::Mesh m_cube, m_plane;
    PlayerMeshes m_playerMeshes;
    unsigned m_emptyVao = 0;
    // T018：玩家骑手换成零件树（game/rider_rig）。下面三个只给画面用，不进 CSV
    gfx::Mesh m_cyl;                       // 车轮的 12 边形圆柱
    RiderRig m_rig;
    BoxShell m_boxShell;
    glm::mat4 m_boxWorld{1.f};
    glm::vec3 m_eyeInBox{-.15f, .56f, 0.f};
    std::vector<glm::vec3> m_rigEuler;
    double m_wheelDist = 0.0, m_wheelDistPrev = 0.0;  // 车轮滚过的距离 m（沿车头方向，推车后退为负）
    int m_footSide = -1;                   // 这次撑地伸哪条腿：−1 左、+1 右（撑地开始那一步按倾角定）
    ui::Layout m_rideLayout;
    gfx::Camera m_camera;
    ViewFrame m_frame;

public:
    ~RideFlatScene() override;
};

}  // namespace game
