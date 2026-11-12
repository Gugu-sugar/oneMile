#include "gfx/camera.h"

#include <glm/gtc/matrix_transform.hpp>

namespace gfx {

glm::mat4 Camera::view() const {
    // lookAt 构造一组正交基：z = normalize(eye − target)（相机的「后」），x = up × z，y = z × x，
    // 再把世界平移 −eye。结果是「把整个世界搬到相机面前」的那个矩阵。
    return glm::lookAt(eye, target, up);
}

glm::mat4 Camera::proj(float aspect) const {
    // OpenGL 约定：NDC 深度范围 [-1, 1]（没有定义 GLM_FORCE_DEPTH_ZERO_TO_ONE）
    return glm::perspective(glm::radians(fovYDeg), aspect, nearZ, farZ);
}

}  // namespace gfx
