#pragma once
#include <vector>

#include "box/box_scene.h"
#include "core/metrics.h"
#include "gfx/instancing.h"
#include "ride/road_surface.h"
#include "ride/vehicle.h"

namespace game {

// T012：路面事件的画法和 CSV 列，city 和 road_test 两个场景共用。

// 路面事件 → 实例数据（单位立方体）：
//   减速带：沿中线切成 0.5 m 一段，黄黑相间的扁盒子
//   坑洼：深色、井盖：灰色的八边形薄片（两块转 45° 的方块叠成），贴在路面上方，画面上不下凹
void appendRoadFxInstances(const ride::RoadSurface& road, std::vector<gfx::InstanceData>& out);
// 马路牙子的斜坡（T012，F015）：台阶矩形 r（顶高 top）四边各画一块倾斜的薄板，顶面从台阶边沿的 top
// 斜着落到外面 bevel 远处的 0，和 RoadSurface::stepPart 的斜坡一致。和同高的邻块相接的那几边被邻块盖住，看不见
void appendCurbRamps(const ride::Rect2& r, double top, double bevel, const glm::vec3& color,
                     std::vector<gfx::InstanceData>& out);
// 俯视调试视图里的标记柱：每个路面事件上方一根彩色细柱子（几百米高处也看得见）
void appendRoadFxMarkers(const ride::RoadSurface& road, std::vector<gfx::InstanceData>& out);

// 路面事件的调参（city.bump_* 等）：city 和 road_test 共用同一组，改一处两边都生效
void defRoadTuning();
ride::RoadParams readRoadTuning();

// 有路面的场景才登记的 CSV 列（旧场景的 CSV 列不变）
struct RoadMetrics {
    int heave = -1, pitch = -1, suspF = -1, suspR = -1, airF = -1, airR = -1, roadF = -1, roadR = -1, shelf = -1,
        shelfAcc = -1, feature = -1, friesTop = -1, friesSpread = -1;
    void registerCols(core::Metrics& m);
    void write(core::Metrics& m, const ride::Vehicle::State& s, const box::BoxScene& box) const;
};

}  // namespace game
