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
// 第一次 draw 时生成网格、建 GL 资源
class CarRenderer {
public:
    // prev / curr：上一步和这一步的位置，alpha 插值（和玩家的车一样，渲染帧和物理步不同步时不抖）
    void draw(gfx::Shader& sh, const ride::CarTraffic& cars, const std::vector<CarPose>& prev, double alpha,
              const glm::mat4& cullViewProj);
    size_t trianglesPerCar() const { return m_triangles; }
    int lastVisible() const { return m_lastVisible; }

private:
    bool m_tried = false;
    gfx::InstancedMesh m_paint, m_glass, m_black, m_lamp;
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
