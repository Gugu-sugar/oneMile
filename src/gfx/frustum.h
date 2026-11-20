#pragma once
#include <array>

#include <glm/glm.hpp>

namespace gfx {

// 视锥（T010，D040）：相机能看到的那个截头四棱锥，由 6 个平面围成（左、右、下、上、近、远）。
//
// 平面提取用 Gribb–Hartmann 方法：设 M = proj · view，世界坐标点 p 的裁剪坐标是 c = M·(p,1)。
// 点在视锥内 ⇔ −c.w ≤ c.x ≤ c.w，y、z 同理（OpenGL 的 NDC 范围 [−1, 1]）。
// 记 M 的第 i 行为 rᵢ，则 c.x = r₀·p、c.w = r₃·p，于是「c.x ≥ −c.w」就是 (r₃ + r₀)·p ≥ 0 ——
// 这正是一个平面方程 n·p + d ≥ 0。六个不等式给出六个平面：
//   左 r₃+r₀   右 r₃−r₀   下 r₃+r₁   上 r₃−r₁   近 r₃+r₂   远 r₃−r₂
// 再把 (n, d) 除以 |n|，n·p + d 就成了点到平面的有符号距离（米），可以直接和球半径比较。
// 法线都朝视锥里面。
struct Plane {
    glm::vec3 n{0.0f};  // 单位法线，朝视锥内
    float d = 0.0f;
    float distance(const glm::vec3& p) const { return glm::dot(n, p) + d; }
};

class Frustum {
public:
    enum Side { Left, Right, Bottom, Top, Near, Far };

    Frustum() = default;
    explicit Frustum(const glm::mat4& viewProj) { extract(viewProj); }
    void extract(const glm::mat4& viewProj);

    // 包围球测试：球心到某个平面的有符号距离 < −r，就整个在那个平面外面 → 一定看不见。
    // 这是保守判断：斜着擦过视锥角落的球可能被判成「可见」而多画，但绝不会把看得见的漏掉。
    bool sphereVisible(const glm::vec3& center, float radius) const;

    const Plane& plane(Side s) const { return m_planes[s]; }

private:
    std::array<Plane, 6> m_planes{};
};

}  // namespace gfx
