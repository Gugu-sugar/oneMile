#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "core/metrics.h"
#include "gfx/instancing.h"
#include "gfx/shader.h"
#include "ride/clutter.h"
#include "ride/road_surface.h"
#include "ride/vehicle.h"

namespace game {

// T017：占道杂物的调参、CSV 列和画法（city 和 delivery 场景用）。摆放和运动在 ride/clutter。

void defClutterTuning();
ride::ClutterParams readClutterTuning();

// 画杂物。每件杂物由几个「部件」拼成，部件只有三种形状：单位立方体、单位圆柱、单位圆锥台。
// 同一种形状的部件不管属于哪件杂物、什么颜色，都放进同一个实例缓冲（实例 = 模型矩阵 + 颜色，D043），
// 所以全城的杂物一共只要 3 次 draw call。
//   部件的模型矩阵 = 杂物在世界里的位置和朝向 × 部件在杂物里的位置、朝向、缩放
// 剔除：离玩家超过 clutter.draw_dist 的不画；剩下的按包围球做视锥剔除（骑行相机）。
// 高度按路面取（人行道上就高出马路牙子），只是画面，不进模拟。
class ClutterRenderer {
public:
    // 布局变了（重新摆杂物）时调用：把每件杂物拆成部件（CPU 上算好，每帧只乘位置）。不需要 GL
    void setLayout(const ride::ClutterLayout& layout, const ride::RoadSurface& road);
    // alpha：两步之间插值（醒着的杂物在动，渲染帧和物理步不同步时不抖）；player：玩家位置（距离剔除）。
    // overview：俯视调试视图（F2）——不剔除，每组杂物再画一块醒目的彩色标记（几百米高处杂物只有一两个像素）
    void draw(gfx::Shader& sh, const ride::ClutterWorld& w, const ride::RoadSurface& road, double alpha,
              const glm::mat4& cullViewProj, const glm::dvec2& player, double drawDist, bool overview);
    int lastVisible() const { return m_lastVisible; }       // 这一帧画了几件（含路边摊）
    int lastInstances() const { return m_lastInstances; }   // 这一帧的部件实例数
    int drawCallsPerFrame() const { return 3; }
    int partCount() const { return static_cast<int>(m_parts.size()); }

    // 一个部件：形状、在杂物局部坐标系里的矩阵（x 右、y 上、z 后；杂物的车头 / 正面朝 −z）、颜色
    enum class Prim : std::uint8_t { Cube, Cylinder, Cone };
    struct Part {
        Prim prim;
        glm::mat4 local;
        glm::vec3 color;
    };

private:
    bool m_tried = false;
    gfx::InstancedMesh m_mesh[3];
    std::vector<Part> m_parts;
    std::vector<int> m_first, m_count;      // 第 i 件会动的杂物的部件在 m_parts 里的范围
    std::vector<float> m_radius, m_halfH;   // 包围球半径、高度的一半
    // 路边摊不动：部件的世界矩阵生成时就算好
    struct StaticInst {
        Prim prim;
        gfx::InstanceData d;
    };
    std::vector<StaticInst> m_stallInst;
    std::vector<int> m_stallFirst, m_stallCount;
    std::vector<glm::vec4> m_stallSphere;  // xyz 球心，w 半径
    std::vector<gfx::InstanceData> m_markers;  // 俯视图里每组一块标记（黄 单车、红 施工、紫 路边摊、绿 垃圾点、棕 纸箱）
    std::vector<gfx::InstanceData> m_frame[3];
    int m_lastVisible = 0, m_lastInstances = 0;
};

// 有杂物的场景才登记的 CSV 列
struct ClutterMetrics {
    int count = -1, awake = -1, moved = -1, hits = -1, hash = -1, hit = -1, hitId = -1, dv = -1, pen = -1;
    void registerCols(core::Metrics& m);
    void write(core::Metrics& m, const ride::ClutterWorld& w, const ride::Vehicle::State& s) const;
};

}  // namespace game
