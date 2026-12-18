#pragma once
#include <cstdint>
#include <vector>

#include "game/cars_fx.h"
#include "game/clutter_fx.h"
#include "game/road_fx.h"
#include "game/swarm_fx.h"
#include "game/traffic_fx.h"
#include "game/scenes/ride_flat.h"
#include "game/scenes/street_shop.h"
#include "game/scenes/street_tree.h"
#include "game/scenes/street_profile.h"
#include <memory>
#include "gfx/instancing.h"
#include "ride/city_gen.h"
#include "ride/clutter.h"
#include "ride/collision.h"
#include "ride/cars.h"
#include "ride/swarm.h"
#include "ride/traffic.h"

namespace game {

// T010 城市场景：骑行和箱内模拟完全沿用 ride_flat，只把平地换成带种子的 6 × 6 街区城市。
//   · 城市数据来自 ride::generateCity（纯数据），这里只负责把它画出来
//   · 路面、人行道、街区地面合成一次实例化 draw call，所有楼房再一次 draw call
//   · 每帧在 CPU 上按骑行相机做视锥剔除，只把看得见的实例写进实例缓冲
//   · F2（或 tuning city.debug_view = 1）：主画面换成高空俯视，剔除仍按骑行相机算，
//     被剔除的楼房画成半透明红色
// 这张卡里车还能穿过楼房（碰撞是 W3 的另一张卡）。参数：city.*
class CityScene : public RideFlatScene {
public:
    explicit CityScene(std::uint64_t seed);
    ~CityScene() override;
    void registerMetrics(core::Metrics& m) override;
    void fixedUpdate(const core::InputState& input, double dt) override;
    void writeMetrics(core::Metrics& m) const override;
    void render(const core::RenderContext& ctx, double alpha) override;
    void debugUI() override;

    const ride::CityLayout& layout() const { return m_layout; }

protected:
    void adjustView(ViewFrame& f, float aspect) override;
    void drawGround() override;
    void drawWorld() override;
    // T011 碰撞
    const std::vector<ride::Aabb2>* obstacles() const override { return &m_colliders; }
    // T016 汽车：没有车时返回 nullptr（回归用：和 T016 之前逐位相同）
    const std::vector<ride::MovingObb>* movers() const override { return m_movers.empty() ? nullptr : &m_movers; }
    glm::vec3 clipCamera(const glm::vec3& from, const glm::vec3& eye) const override;
    void drawPhoneContents() override;
    // T012 路面：city.road_events = 0 时返回 nullptr（回归用：和 T012 之前逐位相同）
    const ride::RoadSurface* road() const override;
    // T013：delivery 场景在俯视调试视图里画路线
    bool debugViewOn() const { return debugView(); }
    // T015 红绿灯：灯和灯色读这里（以后的车流、骑手群、交警路口也读它）
    const ride::TrafficLights& trafficLights() const { return m_lights; }
    double simTime() const { return m_simTime; }  // 场景的物理时间 s（步数 × dt；R、Enter 不重置）
    const ride::RedRunDetector& redRuns() const { return m_redRun; }
    // T016 车流（以后的骑手群、交警路口也读它）
    const ride::CarTraffic& carTraffic() const { return m_cars; }
    // T017 占道杂物：会被撞开的杂物交给 Vehicle（可写）；关掉杂物时返回 nullptr（回归用：和 T016 逐位相同）
    ride::DynBodies* dynBodies() override { return m_clutter.dyn(); }
    const ride::ClutterWorld& clutter() const { return m_clutter; }
    // delivery 把订单候选点交进来，杂物重新摆一遍、避开它们（D066）
    void setClutterSpots(std::vector<glm::dvec2> spots);
    void resetClutter() { m_clutter.reset(); m_watchBody = -1; }  // 所有杂物回原位（R 重来、Enter 下一单）
    // T018 骑手群（以后的交警路口也可能读它）；R 重来、Enter 下一单时清空（骑手群是事件，不属于城市）
    const ride::RiderSwarm& riderSwarm() const { return m_swarm; }
    void clearSwarm() { m_swarm.clear(); m_riderPrev.clear(); }
    // T026：一局三单按第几单改路况（杂物密度、骑手群概率 / 冷却 / 人数）。每步从 tuning 读完参数后调用；
    // 默认不改，旧场景逐位不变。参数变了照旧触发重摆 / 重建（和在 F1 里拖滑块一样）
    virtual void adjustClutter(ride::ClutterParams& /*p*/) const {}
    virtual void adjustSwarm(ride::SwarmParams& /*p*/) const {}

private:
    ride::CityParams readCityParams() const;
    ride::RoadParams readRoadParams() const;
    void rebuildRoad(const ride::RoadParams& p);
    void regenerate(const ride::CityParams& p);
    void rebuildTraffic(const ride::TrafficParams& p);  // T015：摆灯、重建灯的实例和碰撞体
    void rebuildCars(const ride::CarParams& p);         // T016：建车道图、撒车（灯或城市变了也要重建）
    void rebuildClutter(const ride::ClutterParams& p);  // T017：摆杂物（城市、路面、候选点变了也要重建）
    void rebuildSwarm(const ride::SwarmParams& p);     // T018：骑手群（城市、灯、参数变了都重来）
    void updateColliders();                             // m_colliders = 楼房 + 边界墙 + 灯杆 + 路边摊
    bool debugView() const;
    ride::ClutterParams clutterParams() const;  // T026：tuning + adjustClutter
    ride::SwarmParams swarmParams() const;      // T026：tuning + adjustSwarm

    // 一批要画的实例和它们的包围球（世界坐标），生成城市时算好，每帧只做剔除
    struct Batch {
        std::vector<gfx::InstanceData> all;
        std::vector<glm::vec4> spheres;          // xyz = 球心，w = 半径
        std::vector<gfx::InstanceData> visible;  // 这一帧通过剔除的
        std::vector<gfx::InstanceData> culled;   // 这一帧被剔除的（调试视图用）
        void clear() { all.clear(); spheres.clear(); }
        void add(const glm::vec3& center, const glm::vec3& size, const glm::vec3& color);
        void cull(const glm::mat4& viewProj, bool keepCulled);
    };

    std::uint64_t m_seed;
    ride::CityParams m_params;
    ride::CityLayout m_layout;
    Batch m_ground, m_buildings;
    std::vector<ride::Aabb2> m_colliders;      // T011：楼房底面 + 地图边界墙（由城市数据生成）+ 灯杆 + 路边摊
    std::vector<ride::Aabb2> m_baseColliders;  // 不含路边摊的那部分（T017：杂物重摆时只换路边摊）
    ride::RoadParams m_roadParams;
    ride::RoadSurface m_road;                  // T012：台阶 + 减速带 + 坑洼 + 井盖
    std::vector<gfx::InstanceData> m_roadFx;   // T012：路面事件的实例（不剔除，总共几百个）
    std::vector<gfx::InstanceData> m_roadMarkers;  // T012：俯视调试视图里的标记柱
    // T015 红绿灯
    ride::TrafficParams m_trafficParams;
    ride::TrafficLights m_lights;
    ride::RedRunDetector m_redRun;
    long long m_steps = 0;    // 物理步数（灯的时钟；不累加浮点）
    double m_simTime = 0.0;   // = m_steps × dt
    std::vector<gfx::InstanceData> m_trafficStatic, m_trafficLamps;
    // T016 车流
    ride::CarParams m_carParams;
    ride::CarTraffic m_cars;
    std::vector<ride::MovingObb> m_movers;  // 这一步给 Vehicle::step 的会动障碍（车流先走以后的位置）
    std::vector<CarPose> m_carPrev;          // 上一步每辆车的位置（渲染插值）
    CarRenderer m_carRenderer;
    // T017 占道杂物
    ride::ClutterParams m_clutterParams;
    ride::ClutterWorld m_clutter;
    std::vector<glm::dvec2> m_clutterSpots;  // 要避开的点（delivery 里是当前这一单的起点和目的地，D067；city 里为空）
    // 最近一次被玩家撞到的那件：停下（睡着）时打一行日志，滑了多远、转了多少（和手算的 v² / 2a 对照）
    int m_watchBody = -1;
    glm::dvec2 m_watchPos{0.0};
    double m_watchYaw = 0.0, m_watchV = 0.0;
    ClutterRenderer m_clutterRenderer;
    // T018 骑手群
    ride::SwarmParams m_swarmParams;
    ride::RiderSwarm m_swarm;
    std::vector<RiderPrev> m_riderPrev;  // 上一步每个骑手的沿路坐标（渲染插值）
    SwarmRenderer m_swarmRenderer;
    int m_riderHits = 0;      // 玩家撞上骑手的累计次数
    int m_riderHitEvent = 0;  // 这一步和骑手：0 无，1 轻碰，2 撞车
    double m_alpha = 1.0;                    // 这一帧的渲染插值系数
    bool m_debugToggle = false;  // F2

    // GL 资源
    bool m_cityGlTried = false;
    gfx::Shader m_instShader;
    gfx::Shader m_streetShader;
    gfx::InstancedMesh m_trimMesh;
    Batch m_trim, m_treeSoil;
    gfx::Texture2D m_aggregate;
    trees::Grove m_trees;
    std::unique_ptr<street::Profile> m_profile;
    bool m_rideGround=false;
    bool m_streetTried = false;
    int m_streetMode = 0;
    bool m_cityFinish=false, m_sample=false;
    Batch m_skyline, m_outerGround;
    double m_treeGap = 0;
    glm::vec3 m_teal{}, m_orange{};
    void buildStreet();
    // 对应 street.frag 中 uKind 从 5 开始的各材质，使用同一立方体网格分批提交。
    enum ShopPart { ShopSolid, ShopGlass, ShopLamp, ShopFront, ShopBlade, ShopAwning, ShopMenu, ShopFan, ShopPoster, ShopShutter, ShopCount };
    Batch m_shopParts[ShopCount];
    ShopLayout m_shop;
    gfx::Texture2D m_shopText;
    bool m_shopOn=false, m_lettersTried=false;
    float m_signScale=1, m_shopBay=0, m_shopAnchor=0, m_shopDepth=0;
    void buildShop();
    void bindStreet(float kind);
    gfx::InstancedMesh m_groundMesh, m_buildingMesh, m_culledMesh, m_roadFxMesh, m_trafficMesh, m_lampMesh;

    // 剔除统计（渲染侧，不进逐步 CSV；面板实时显示，退出时打一行日志）
    long long m_statFrames = 0, m_statSubmitted = 0;
    // T018 LOD 统计（退出时打一行）：有骑手 / 有车画出来的帧数、每档累计个数、实际三角形和「全用近档」时的三角形
    long long m_lodRiderFrames = 0, m_lodRider[3] = {0, 0, 0}, m_lodRiderTris = 0, m_lodRiderTrisNear = 0;
    long long m_lodRiderSwitches = 0, m_lodCarSwitches = 0;  // 换档累计次数
    long long m_lodCarFrames = 0, m_lodCar[2] = {0, 0}, m_lodCarTris = 0, m_lodCarTrisNear = 0;
    long long m_buildingDrawsLastFrame = 0;

    struct Cols {
        int seed = -1, buildings = -1;
        int crash = -1, scrape = -1, crashCount = -1, lock = -1, walking = -1, pushSpeed = -1, pen = -1;  // T011
    } m_cityCols;
    RoadMetrics m_roadCols;  // T012
    TrafficMetrics m_trafficCols;  // T015
    CarMetrics m_carCols;          // T016
    ClutterMetrics m_clutterCols;  // T017
    SwarmMetrics m_swarmCols;      // T018
};

}  // namespace game
