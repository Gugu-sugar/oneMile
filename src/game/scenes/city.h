#pragma once
#include <cstdint>
#include <vector>

#include "game/road_fx.h"
#include "game/traffic_fx.h"
#include "game/scenes/ride_flat.h"
#include "gfx/instancing.h"
#include "ride/city_gen.h"
#include "ride/collision.h"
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

private:
    ride::CityParams readCityParams() const;
    ride::RoadParams readRoadParams() const;
    void rebuildRoad(const ride::RoadParams& p);
    void regenerate(const ride::CityParams& p);
    void rebuildTraffic(const ride::TrafficParams& p);  // T015：摆灯、重建灯的实例和碰撞体
    bool debugView() const;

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
    std::vector<ride::Aabb2> m_colliders;  // T011：楼房底面 + 地图边界墙（由城市数据生成）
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
    bool m_debugToggle = false;  // F2

    // GL 资源
    bool m_cityGlTried = false;
    gfx::Shader m_instShader;
    gfx::InstancedMesh m_groundMesh, m_buildingMesh, m_culledMesh, m_roadFxMesh, m_trafficMesh, m_lampMesh;

    // 剔除统计（渲染侧，不进逐步 CSV；面板实时显示，退出时打一行日志）
    long long m_statFrames = 0, m_statSubmitted = 0;
    long long m_buildingDrawsLastFrame = 0;

    struct Cols {
        int seed = -1, buildings = -1;
        int crash = -1, scrape = -1, crashCount = -1, lock = -1, walking = -1, pushSpeed = -1, pen = -1;  // T011
    } m_cityCols;
    RoadMetrics m_roadCols;  // T012
    TrafficMetrics m_trafficCols;  // T015
};

}  // namespace game
