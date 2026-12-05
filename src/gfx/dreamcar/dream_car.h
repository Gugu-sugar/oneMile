#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "gfx/mesh.h"

namespace gfx {

// T016（D060 ⑪）：把人之前的作业 dream car 生成的车身变成我们的网格。纯计算，不碰 GL（启动时调一次）。
//
// dream car 的坐标：+x 车头、y 上、z 车宽，单位是「演示单位」（车长 6）。这里转成我们的约定：
// 车头朝 −Z、+X 朝右、Y 上，原点在车的正中、贴地（轮子底在 y = 0），再整体乘 scale。
// 旋转 (x, y, z) → (z, y, −x) 是一个真旋转（行列式 +1），法线跟着同样转、不缩放。
//
// 分三份网格，各一次实例化 draw call：
//   paint：车身漆面（颜色由实例给，按种子随机 = 「换颜色」）
//   glass：车窗（深蓝灰）
//   black：底盘、轮舱、轮胎、前唇、扩散器、侧裙、后视镜座
// 原作业里用 glClipPlane 叠出来的窗框（漆面色）改成按同一组平面给三角形分类：三角形的重心在平面内侧就算窗框。
// 原作业用 glBegin 画的轮毂、门线、大灯罩没有移植（城市里离得远，看不清）。
struct DreamCarModel {
    std::vector<Vertex> paintV, glassV, blackV;
    std::vector<uint32_t> paintI, glassI, blackI;
    // 两个尾灯（刹车灯）：局部坐标的中心和尺寸（轴对齐的盒子）
    glm::vec3 lampCenter[2]{};
    glm::vec3 lampSize{0.0f};
    glm::vec3 boundsMin{0.0f}, boundsMax{0.0f};  // 局部包围盒
    size_t triangles = 0;
};

// steps：曲面片的细分（原作业默认 24；城市里用 8）。每块曲面片每边切 max(minN, steps / 2) 段，
// 原作业 minN 写死 6，所以 steps ≤ 12 时都一样。
// T018 LOD 远档：coarse = true 时 minN 用 1，轮胎扫掠体降到 10 段 × 6 边、排气管 4 段 × 4 边
DreamCarModel buildDreamCar(int steps, float scale, bool coarse = false);

}  // namespace gfx
