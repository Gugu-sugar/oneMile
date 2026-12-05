#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "core/metrics.h"
#include "gfx/instancing.h"
#include "gfx/shader.h"
#include "ride/cars.h"
#include "ride/vehicle.h"

namespace game {

// T016：车流的调参、CSV 列和画法（city 和 delivery 场景用）。逻辑在 ride/cars。

void defCarTuning();
ride::CarParams readCarTuning();

// 一辆车画在哪：位置（世界 XZ）和朝向角（绕 Y，车头朝 −Z 时为 0）
struct CarPose {
    glm::dvec2 pos{0.0};
    double yaw = 0.0;
};
CarPose carPose(const ride::CarTraffic& cars, const ride::Car& c);

// 画车：dream car 的三份网格（漆面、车窗、黑色件）+ 尾灯，各一次实例化 draw call；包围球视锥剔除。
// 第一次 draw 时生成网格、建 GL 资源。
// LOD（T018 阶段 ③）：生成两套 dream car——近档细分 cars.subdiv（8）、远档细分 cars.subdiv_far（3）；
// 离骑行相机超过 cars.lod_m 用远档，切换带迟滞（gfx::pickLod，和骑手共用 swarm.lod_hyst）。
// 两档各三份网格，最多 6 次 draw call；尾灯是盒子，不分档。
class CarRenderer {
public:
    // prev / curr：上一步和这一步的位置，alpha 插值（和玩家的车一样，渲染帧和物理步不同步时不抖）
    void draw(gfx::Shader& sh, const ride::CarTraffic& cars, const std::vector<CarPose>& prev, double alpha,
              const glm::mat4& cullViewProj, const glm::vec3& rideEye);
    size_t trianglesPerCar() const { return m_triangles; }          // 近档一辆车的三角形数
    size_t trianglesPerCarFar() const { return m_trianglesFar; }    // 远档
    int lastVisible() const { return m_lastVisible; }
    int lastLevelCount(int lvl) const { return m_levelCount[lvl]; }  // 上一帧近档 / 远档各画了几辆
    long long lastTriangles() const { return m_lastTris; }           // 上一帧车身三角形总数（不含尾灯）
    int lastDrawCalls() const { return m_lastDraws; }
    int lastSwitches() const { return m_lastSwitches; }  // 上一帧有几辆车换了档

private:
    bool m_tried = false;
    gfx::InstancedMesh m_paint, m_glass, m_black, m_lamp;
    gfx::InstancedMesh m_paintFar, m_glassFar, m_blackFar;
    std::vector<int> m_lod;  // 每辆车（下标）上一帧的档位：0 近、1 远；纯画面状态
    int m_levelCount[2] = {0, 0};
    size_t m_trianglesFar = 0;
    long long m_lastTris = 0;
    int m_lastDraws = 0, m_lastSwitches = 0;
    std::vector<gfx::InstanceData> m_paintF, m_glassF, m_blackF;
    glm::vec3 m_lampCenter[2]{};
    glm::vec3 m_lampSize{0.0f};
    size_t m_triangles = 0;
    int m_lastVisible = 0;
    std::vector<gfx::InstanceData> m_paintI, m_glassI, m_blackI, m_lampOn, m_lampOff;
};

// 有车的场景才登记的 CSV 列
struct CarMetrics {
    int count = -1, stopped = -1, nearest = -1, hits = -1, hash = -1, slide = -1, carHit = -1, hitId = -1;
    void registerCols(core::Metrics& m);
    void write(core::Metrics& m, const ride::CarTraffic& cars, const ride::Vehicle::State& s) const;
};

}  // namespace game
