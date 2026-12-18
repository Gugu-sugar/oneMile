#pragma once
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "core/metrics.h"
#include "gfx/instancing.h"
#include "gfx/shader.h"
#include "game/rider_rig.h"
#include "ride/road_surface.h"
#include "ride/swarm.h"
#include "ride/vehicle.h"

namespace game {

// T018：骑手群的调参、CSV 列和画法（city 和 delivery 场景用）。逻辑在 ride/swarm。

void defSwarmTuning();
// 相机后距读 cam.distance，汽车车身外沿读 cars.lane_offset + cars.width_m / 2（都是 tuning，不读渲染状态）
ride::SwarmParams readSwarmTuning();

// 每个骑手上一步的沿路坐标（渲染插值）
struct RiderPrev {
    int uid = -1;
    double x = 0.0;
    double travelled = 0.0;  // 蹬车、车轮转角也要插值，不然 30 FPS 和 120 Hz 物理之间会一跳一跳
};

// 画骑手（T018）：每个骑手是一棵零件树（game/rider_rig），按骑过的距离蹬车、转车轮，
// 冲出路口前左右看、离玩家近时转头看玩家。
// LOD（阶段 ③）：按骑手到骑行相机的距离分三档——近档全零件 + 全部动画，中档 7 个零件只转车轮，
// 远档 2 个盒子不动，再远不画；每个骑手记住上一帧的档位，切换带迟滞（gfx::pickLod）。
// 不管哪一档、哪个骑手，同一种网格（立方体、12 边形圆柱、6 边形圆柱）都塞进同一个实例缓冲，
// 加上近档人物的圆肩体，一种网格一次 draw call，最多 4 次。
class SwarmRenderer {
public:
    // playerPos = 玩家车身中心（世界 XZ），扭头看玩家用；simNow = 这一帧对应的场景时间 s（两步之间插值），
    // 头部转动的平滑按它走：暂停时不动，快进时也追得上（用墙上时钟的话，快进截图里头永远转不过来）。
    // rideEye = 骑行相机的位置（选 LOD 档位用；俯视调试视图里也按它选，看得出档位怎么分）
    void draw(gfx::Shader& sh, const ride::RiderSwarm& sw, const std::vector<RiderPrev>& prev, double alpha,
              const ride::RoadSurface* road, const glm::mat4& cullViewProj, bool overview, const glm::dvec2& playerPos,
              double simNow, const glm::vec3& rideEye);
    int lastVisible() const { return m_lastVisible; }
    int lastParts() const { return m_lastParts; }
    // F1 面板 / 自测用的统计（上一帧）：每档画了几人、几个零件实例；三角形总数；draw call 次数
    int lastLevelCount(int lvl) const { return m_levelCount[lvl]; }
    int lastLevelParts(int lvl) const { return m_levelParts[lvl]; }
    long long lastTriangles() const { return m_lastTris; }
    int lastDrawCalls() const { return m_lastDraws; }
    int lastSwitches() const { return m_lastSwitches; }  // 上一帧有几个骑手换了档（自测「不来回闪」用）
    // 每一档一个骑手的零件数和三角形数（近 / 中 / 远），F1 和文档用
    int partsPerRider(int lvl) const;
    int trianglesPerRider(int lvl) const;

private:
    bool m_tried = false;
    gfx::InstancedMesh m_cube, m_cyl, m_cyl6, m_rounded;
    std::vector<gfx::InstanceData> m_instCube, m_instCyl, m_instCyl6, m_instRounded;
    std::unordered_map<int, int> m_lod;  // 每个骑手（uid）上一帧的档位（0 近 / 1 中 / 2 远 / 3 不画）：纯画面状态
    int m_levelCount[4] = {0, 0, 0, 0}, m_levelParts[3] = {0, 0, 0};
    long long m_lastTris = 0;
    int m_lastDraws = 0, m_lastSwitches = 0;
    RiderRig m_rig;
    std::vector<glm::vec3> m_euler;
    std::unordered_map<int, float> m_headYaw;  // 每个骑手（uid）当前的头部偏航：纯画面状态，按帧时间追目标
    double m_lastSim = -1.0;
    int m_lastVisible = 0, m_lastParts = 0;
};

// 有骑手群的场景才登记的 CSV 列
struct SwarmMetrics {
    int count = -1, events = -1, rolls = -1, nearest = -1, hits = -1, hash = -1, riderHit = -1, trigger = -1;
    void registerCols(core::Metrics& m);
    // riderHits：玩家撞上骑手的累计次数；riderHitEvent：这一步和骑手 0 无 / 1 轻碰 / 2 撞车
    void write(core::Metrics& m, const ride::RiderSwarm& sw, const ride::Vehicle::State& s, int riderHits,
               int riderHitEvent) const;
};

}  // namespace game
