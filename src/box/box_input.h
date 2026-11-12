#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace box {

// 车 → 箱子的唯一接口（tech-spec §2，单向耦合：箱子不反过来影响车）。
// 所有向量都在**箱子坐标系**里：x 向右、y 向上、z 向后（车头朝 -z），原点在箱子中心。
//
// 箱内模拟（汤、薯条）用等效重力 g_eff = R⁻¹·g − linAccel 来计算：
//   站在箱子里看，加速时东西往后倒，就像重力多了一个向后的分量。
struct BoxInput {
    glm::vec3 linAccel{0.0f};  // 箱子中心的线加速度 (m/s²)，不含重力
    glm::vec3 angVel{0.0f};    // 角速度 (rad/s)
    glm::vec3 angAccel{0.0f};  // 角加速度 (rad/s²)
    glm::quat tilt{1, 0, 0, 0};  // 箱体相对世界竖直方向的姿态：只含倾斜和俯仰，不含航向
    float impulse = 0.0f;      // 本步的碰撞冲击强度（0 表示无；T003 没有碰撞，恒为 0）

    // 等效重力（箱子坐标系）。静止时是 (0, -9.81, 0)
    glm::vec3 effectiveGravity(float g = 9.81f) const {
        return glm::inverse(tilt) * glm::vec3(0.0f, -g, 0.0f) - linAccel;
    }
};

}  // namespace box
