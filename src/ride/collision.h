#pragma once
#include <vector>

#include <glm/glm.hpp>

namespace ride {

struct CityLayout;

// 二维碰撞（T011）：只在世界 XZ 平面上做（tech-spec §5）。二维点 glm::dvec2 存的是 (x, z)。
// 纯计算，不碰 GL，可以单元测试。

// 轴对齐包围盒：楼房的底面、地图边界墙；以后的杂物
struct Aabb2 {
    glm::dvec2 min{0.0}, max{0.0};
    glm::dvec2 center() const { return (min + max) * 0.5; }
    glm::dvec2 half() const { return (max - min) * 0.5; }
};

// 有向包围盒：车。两根轴 u、v 互相垂直且是单位向量，halfU、halfV 是沿两根轴的半长
struct Obb2 {
    glm::dvec2 center{0.0};
    glm::dvec2 u{1.0, 0.0}, v{0.0, 1.0};
    double halfU = 0.5, halfV = 0.5;
};

struct Contact {
    glm::dvec2 normal{0.0};  // 单位法线，从障碍物指向车：车沿它移动 depth 就刚好分开
    double depth = 0;        // 穿透深度 m（> 0）
};

// 分离轴测试（SAT）：两个凸多边形不相交 ⇔ 存在一根轴，两者在它上面的投影不重叠。
// 对两个矩形，只需要测 4 根轴：AABB 的 x、z 和 OBB 的 u、v（各自的边的法线）。
// 4 根轴上都重叠 → 相交。重叠量最小的那根轴就是「最省力的推出方向」，重叠量就是穿透深度。
// 只碰到边（重叠量 = 0）不算相交。
bool obbVsAabb(const Obb2& a, const Aabb2& b, Contact& out);
// OBB 对 OBB（T016：车对汽车，两个都会转）：测两个盒子各自的两根边法线，共 4 根轴。
// 约定和 obbVsAabb 相同：法线从 b 指向 a，a 沿法线移动 depth 刚好分开；只碰到边不算相交
bool obbVsObb(const Obb2& a, const Obb2& b, Contact& out);

// 会动、有质量的障碍物（T016：汽车）。碰撞时按冲量法和玩家交换动量（D059）
struct MovingObb {
    Obb2 box;
    glm::dvec2 vel{0.0};  // 世界 XZ 的速度 m/s
    double mass = 1200.0; // kg
    int id = -1;          // 由提供者自己定（车流里是车的编号；骑手群是 RiderSwarm::kIdBase + 骑手编号）
    // 撞车还是轻碰怎么判（T018，D072）：false = 相对法向速度 ≥ ride.crash_speed（T016 汽车）；
    // true = 玩家自己的 |Δv| ≥ ride.crash_speed（T018 骑手，和 T017 杂物同一个判法）
    bool crashByDv = false;
};

// 城市的碰撞体：每栋楼底面一个 AABB，再加地图四周 4 堵边界墙（厚 thickness，贴在地图外沿外侧）
std::vector<Aabb2> cityColliders(const CityLayout& city, double wallThickness = 5.0);

// 三维线段对三维 AABB（slab 法）：线段 p0→p1 进入盒子时的参数 t ∈ [0, 1]。不相交返回 false。
// 相机避墙用：从车到相机连一条线，碰到楼就把相机拉到碰撞点前面。
bool segmentVsBox(const glm::dvec3& p0, const glm::dvec3& p1, const glm::dvec3& bmin, const glm::dvec3& bmax,
                  double& tEnter);

}  // namespace ride
