#include <doctest/doctest.h>

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "gfx/frustum.h"

using gfx::Frustum;

namespace {

// 已知相机：在原点看向 -Z，垂直视角 90°、宽高比 1，近 1 m、远 100 m。
// 90° 时视锥的侧面是 45° 斜面：深度 d 处，左右上下边界都在 ±d。
Frustum knownFrustum() {
    const glm::mat4 proj = glm::perspective(glm::radians(90.0f), 1.0f, 1.0f, 100.0f);
    const glm::mat4 view = glm::lookAt(glm::vec3(0.0f), glm::vec3(0, 0, -1), glm::vec3(0, 1, 0));
    return Frustum(proj * view);
}

}  // namespace

TEST_CASE("视锥：平面提取得到正确的有符号距离（A4）") {
    const Frustum f = knownFrustum();
    using S = Frustum::Side;
    // 近平面 z = -1，法线朝 -Z（朝视锥内）
    CHECK(f.plane(S::Near).distance({0, 0, -1}) == doctest::Approx(0.0).epsilon(1e-4));
    CHECK(f.plane(S::Near).distance({0, 0, -5}) == doctest::Approx(4.0).epsilon(1e-4));
    // 远平面 z = -100
    CHECK(f.plane(S::Far).distance({0, 0, -100}) == doctest::Approx(0.0).epsilon(1e-3));
    CHECK(f.plane(S::Far).distance({0, 0, -90}) == doctest::Approx(10.0).epsilon(1e-3));
    // 右平面过原点、45°：点 (10, 0, -10) 正好在面上，(0, 0, -10) 在里面 10/√2
    CHECK(f.plane(S::Right).distance({10, 0, -10}) == doctest::Approx(0.0).epsilon(1e-4));
    CHECK(f.plane(S::Right).distance({0, 0, -10}) == doctest::Approx(10.0 / std::sqrt(2.0)).epsilon(1e-4));
    CHECK(f.plane(S::Top).distance({0, 10, -10}) == doctest::Approx(0.0).epsilon(1e-4));
    // 法线都已归一化
    for (int s = 0; s < 6; ++s) CHECK(glm::length(f.plane(static_cast<S>(s)).n) == doctest::Approx(1.0f));
}

TEST_CASE("视锥：包围球测试（前方、身后、远平面外、和侧面相交）（A4）") {
    const Frustum f = knownFrustum();
    CHECK(f.sphereVisible({0, 0, -10}, 1.0f));        // 正前方
    CHECK_FALSE(f.sphereVisible({0, 0, 10}, 1.0f));   // 身后
    CHECK_FALSE(f.sphereVisible({0, 0, -150}, 1.0f)); // 远平面外
    CHECK(f.sphereVisible({0, 0, -100.5f}, 1.0f));    // 跨过远平面：保守地算可见
    // 深度 10 处右边界在 x = 10。球心 x = 11 离右平面 1/√2 ≈ 0.71 < 半径 1 → 相交，可见
    CHECK(f.sphereVisible({11, 0, -10}, 1.0f));
    // 球心 x = 13 离右平面 3/√2 ≈ 2.12 > 1 → 整个在外面
    CHECK_FALSE(f.sphereVisible({13, 0, -10}, 1.0f));
    CHECK_FALSE(f.sphereVisible({0, -13, -10}, 1.0f));  // 下面
    CHECK(f.sphereVisible({0, 0, -0.5f}, 1.0f));        // 跨过近平面，可见
}

TEST_CASE("视锥：相机移动、转向后结果跟着变") {
    // 相机在 (100, 2, 0) 看向 +X
    const glm::mat4 proj = glm::perspective(glm::radians(60.0f), 16.0f / 9.0f, 0.1f, 800.0f);
    const glm::mat4 view = glm::lookAt(glm::vec3(100, 2, 0), glm::vec3(101, 2, 0), glm::vec3(0, 1, 0));
    const Frustum f(proj * view);
    CHECK(f.sphereVisible({200, 2, 0}, 5.0f));
    CHECK_FALSE(f.sphereVisible({0, 2, 0}, 5.0f));     // 身后 100 m
    CHECK_FALSE(f.sphereVisible({100, 2, 100}, 5.0f)); // 正侧方
}
