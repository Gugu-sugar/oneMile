#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "ride/collision.h"

namespace ride {

// 二维刚体（T017：占道杂物，D059）。只在世界 XZ 平面上动：平移 + 绕竖直轴转。纯计算，可以单元测试。
// 公式和推导见 docs/algorithms/collision.md「带转动的二维冲量」。
//
// 约定（和车辆的航向一致）：
//   · 二维点 glm::dvec2 存 (x, z)
//   · 朝向 yaw：长边方向 fwd = (−sin yaw, −cos yaw)，yaw = 0 时朝 −Z；右边 right = (cos yaw, −sin yaw)
//   · 角速度 ω = d yaw / dt（正 = 俯视逆时针，和「左转航向增大」一致）
//   · 随刚体转动的向量 r 的变化率 dr/dt = ω · perp(r)，perp(r) = (r.z, −r.x)（对 yaw 求导得到）
struct Body2 {
    glm::dvec2 pos{0.0};  // 质心（世界 XZ）
    double yaw = 0.0;
    glm::dvec2 vel{0.0};  // m/s
    double omega = 0.0;   // rad/s
    double invMass = 0.0;     // 1/m；0 = 推不动（楼、汽车）
    double invInertia = 0.0;  // 1/I（绕竖直轴）；0 = 转不动（玩家、楼、汽车）
    double halfLen = 0.5;     // 沿 fwd 的半长 m
    double halfWid = 0.5;     // 沿 right 的半宽 m
    double slideDecel = 4.0;  // 地面摩擦带来的平移减速度 m/s²
    bool awake = false;       // 睡着的刚体不积分（位置一位不变）；被撞到时醒来

    glm::dvec2 fwd() const;
    glm::dvec2 right() const;
    Obb2 obb() const;
    // 刚体上点 p（世界）的速度：v + ω · perp(p − 质心)
    glm::dvec2 pointVel(const glm::dvec2& p) const;
};

// 一批会被玩家撞开的刚体（T017：占道杂物）。Vehicle::step 直接改这里的速度和位置（碰撞是双向的，D066）
struct DynBodies {
    std::vector<Body2> bodies;
    double restitution = 0.2;  // 和玩家相撞时的恢复系数
    double friction = 0.5;     // 切向库仑摩擦系数
};

// 质量 m、长 L、宽 W 的均匀长方形板，绕过质心的竖直轴：I = m (L² + W²) / 12
double boxInertia(double mass, double len, double wid);
// 二维叉积 r × n = perp(r) · n：冲量 j·n 打在离质心 r 的地方，带来的角冲量是 (r × n)·j
double cross2(const glm::dvec2& r, const glm::dvec2& n);

// 碰撞点：a、b 已经知道相交（c 是 obbVsObb(a, b) 的结果，法线从 b 指向 a）。
// 取两个盒子互相插进对方的那几个角的平均位置；一个都没有时（两条边交叉着擦过），取 a 朝 b 最深的那个角
glm::dvec2 contactPoint(const Obb2& a, const Obb2& b, const Contact& c);

struct ImpulseResult {
    double jn = 0.0;  // 法向冲量 N·s（≥ 0；两边不在靠近时为 0）
    double jt = 0.0;  // 切向（摩擦）冲量大小 N·s
};
// 在碰撞点 p、沿法线 n（从 b 指向 a）给两个刚体一对等大反向的冲量：
//   j = −(1 + e)·v_rel·n / (1/m_a + 1/m_b + (r_a × n)²/I_a + (r_b × n)²/I_b)
// 再加切向库仑摩擦（|j_t| ≤ mu·j，和 T016 的 car_friction 同一个写法）。两边在 p 点不在靠近时什么都不做。
// 改了速度的刚体会醒来（invMass > 0 的那一边）
ImpulseResult applyImpulse(Body2& a, Body2& b, const glm::dvec2& p, const glm::dvec2& n, double e, double mu);

// 推出：a、b 沿法线按 1/m 的比例分摊穿透深度 depth（再多推 skin）。两边都推不动时什么都不做
void separate(Body2& a, Body2& b, const glm::dvec2& n, double depth, double skin = 1e-3);

// 地面摩擦下走一步：平移按 slideDecel、转动按 spinDecel 匀减到 0（用这一步的平均速度积分，
// 停下那一步不会冲过头）。两者都减到 0 就睡着。睡着的刚体什么都不做
void integrate(Body2& b, double spinDecel, double dt);

}  // namespace ride
