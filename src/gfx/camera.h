#pragma once
#include <glm/glm.hpp>

namespace gfx {

// 透视相机：就是课上的「观察矩阵 + 投影矩阵」。
//   view()：世界坐标 → 相机坐标（相机在原点、看向 -Z、Y 朝上），即课上的 lookAt
//   proj()：相机坐标 → 裁剪坐标（透视除法之后得到 NDC），即课上的透视投影
// 一个顶点最终的位置是 proj · view · model · 顶点，这就是 MVP。
struct Camera {
    glm::vec3 eye{0.0f, 2.0f, 5.0f};  // 相机位置
    glm::vec3 target{0.0f};           // 看向的点
    glm::vec3 up{0.0f, 1.0f, 0.0f};   // 大致的「上」方向
    float fovYDeg = 60.0f;            // 垂直视角（度）
    float nearZ = 0.1f;               // 近平面
    float farZ = 800.0f;              // 远平面

    glm::mat4 view() const;
    glm::mat4 proj(float aspect) const;
};

}  // namespace gfx
