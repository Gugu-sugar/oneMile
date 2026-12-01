#pragma once
#include <vector>

#include "core/metrics.h"
#include "gfx/instancing.h"
#include "ride/traffic.h"
#include "ride/vehicle.h"

namespace game {

// T015：红绿灯的画法、调参和 CSV 列（city 和 delivery 场景用）。逻辑在 ride/traffic。

// 调参：city.traffic_lights（总开关）和 traffic.*
void defTrafficTuning();
ride::TrafficParams readTrafficTuning();

// 不随时间变的部分（城市变了才重建）：灯杆、横臂、灯箱、三个暗着的灯格、停止线。全部是轴对齐的盒子
void appendTrafficStatic(const ride::TrafficLights& lights, std::vector<gfx::InstanceData>& out);
// 亮着的灯格：每个来车方向一格，按 t 时刻的灯色。画的时候用 uUnlit = 1（不算光照、不加雾）
void appendTrafficLamps(const ride::TrafficLights& lights, double t, std::vector<gfx::InstanceData>& out);
// 俯视调试视图：每个有灯的路口一根柱子，颜色 = 沿 x 方向那一组的灯色
void appendTrafficMarkers(const ride::TrafficLights& lights, double t, std::vector<gfx::InstanceData>& out);

// 有灯的场景才登记的 CSV 列（旧场景的 CSV 列不变）
struct TrafficMetrics {
    int ahead = -1, color = -1, remain = -1, stopDist = -1, redRun = -1, redRuns = -1;
    void registerCols(core::Metrics& m);
    void write(core::Metrics& m, const ride::TrafficLights& lights, const ride::RedRunDetector& det, double t,
               const ride::Vehicle::State& s) const;
};

}  // namespace game
