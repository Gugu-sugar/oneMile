#include <doctest/doctest.h>

#include <cmath>

#include "gfx/shadow.h"

// T021：方向光阴影的 light-space 矩阵（gfx::directionalShadow）

namespace {

// 世界点 → 阴影图坐标 (u, v, 深度)，都在 [0, 1]（和 shaders/common/shadow.glsl 里的换算一样）
glm::vec3 toMap(const gfx::ShadowFrustum& f, const glm::vec3& p) {
    const glm::vec4 c = f.viewProj * glm::vec4(p, 1.0f);
    return glm::vec3(c) / c.w * 0.5f + 0.5f;
}

const glm::vec3 kSun = glm::normalize(glm::vec3(std::cos(0.6f) * std::cos(4.0f), std::sin(0.6f),
                                                -std::cos(0.6f) * std::sin(4.0f)));

}  // namespace

TEST_CASE("阴影：中心投到图中心附近（误差不超过一个纹素），范围内的点都在图里") {
    const int N = 4096;
    const float R = 90.0f;
    const glm::vec3 center(37.3f, 0.0f, -112.8f);
    const auto f = gfx::directionalShadow(kSun, center, R, N, 400.0f, 300.0f);
    CHECK(f.texelWorld == doctest::Approx(2.0f * R / N));
    CHECK(f.depthRange == doctest::Approx(700.0f));
    const glm::vec3 m = toMap(f, center);
    CHECK(std::abs(m.x - 0.5f) <= 1.0f / N + 1e-6f);
    CHECK(std::abs(m.y - 0.5f) <= 1.0f / N + 1e-6f);
    CHECK(m.z > 0.0f);
    CHECK(m.z < 1.0f);
    // 地面上离中心 0.9R 以内的点都在图里（光空间的方块投到地面上是个平行四边形，保证覆盖的是半径 R 的圆盘：
    // 光的 x 轴是水平的，地面上 ±R；y 轴斜着，地面上 ±R / sin(高度角)），中心上方 80 m 的点也在
    auto inside = [&](const glm::vec3& p) {
        const glm::vec3 q = toMap(f, p);
        CHECK(q.x >= 0.0f);
        CHECK(q.x <= 1.0f);
        CHECK(q.y >= 0.0f);
        CHECK(q.y <= 1.0f);
        CHECK(q.z >= 0.0f);
        CHECK(q.z <= 1.0f);
    };
    for (int k = 0; k < 16; ++k) {
        const float a = 6.2831853f * static_cast<float>(k) / 16.0f;
        inside(center + glm::vec3(0.9f * R * std::cos(a), 0.0f, 0.9f * R * std::sin(a)));
    }
    inside(center + glm::vec3(0.0f, 80.0f, 0.0f));
    // 方块外面的点不在图里
    const glm::vec3 far = toMap(f, center + glm::vec3(3.0f * R, 0.0f, 0.0f));
    CHECK((far.x < 0.0f || far.x > 1.0f || far.y < 0.0f || far.y > 1.0f));
}

TEST_CASE("阴影：离光源越近深度越小；同一条光线上的点 (u, v) 相同") {
    const auto f = gfx::directionalShadow(kSun, glm::vec3(0.0f), 50.0f, 2048, 200.0f, 200.0f);
    const glm::vec3 p(3.0f, 0.0f, 4.0f);
    const glm::vec3 a = toMap(f, p);
    const glm::vec3 b = toMap(f, p + kSun * 30.0f);  // 沿光线往太阳方向挪 30 m：挡在 p 前面的投影物
    CHECK(b.z < a.z);
    CHECK(b.x == doctest::Approx(a.x).epsilon(1e-5));
    CHECK(b.y == doctest::Approx(a.y).epsilon(1e-5));
    // 深度差 = 30 m / 深度范围
    CHECK(a.z - b.z == doctest::Approx(30.0f / f.depthRange).epsilon(1e-3));
}

TEST_CASE("阴影：纹素对齐——中心怎么挪，同一个世界点在纹素里的位置不变（影子边缘不闪）") {
    const int N = 4096;
    const float R = 90.0f;
    const glm::vec3 p(12.34f, 5.0f, -56.78f);  // 固定的世界点（比如楼角）
    const auto f0 = gfx::directionalShadow(kSun, glm::vec3(0.0f), R, N, 400.0f, 300.0f);
    const glm::vec3 m0 = toMap(f0, p) * static_cast<float>(N);  // 纹素坐标
    // 模拟骑车：中心每帧挪一点点（远小于一个纹素，也有跨好几个纹素的）
    for (float step : {0.003f, 0.017f, 0.31f, 2.7f, 13.9f}) {
        const glm::vec3 c(step, 0.0f, -0.6f * step);
        const auto f = gfx::directionalShadow(kSun, c, R, N, 400.0f, 300.0f);
        const glm::vec3 m = toMap(f, p) * static_cast<float>(N);
        // 纹素坐标的小数部分不变（整数部分可以变：网格整格平移）
        const float du = m.x - m0.x, dv = m.y - m0.y;
        CHECK(std::abs(du - std::round(du)) < 0.02f);
        CHECK(std::abs(dv - std::round(dv)) < 0.02f);
    }
}

TEST_CASE("阴影：太阳在正上方时矩阵不退化") {
    const auto f = gfx::directionalShadow(glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(1.0f, 0.0f, 2.0f), 10.0f, 1024, 50.0f, 50.0f);
    const glm::vec3 m = toMap(f, glm::vec3(1.0f, 0.0f, 2.0f));
    CHECK(std::isfinite(m.x));
    CHECK(std::abs(m.x - 0.5f) <= 1.0f / 1024 + 1e-6f);
    CHECK(std::abs(m.y - 0.5f) <= 1.0f / 1024 + 1e-6f);
    // 正上方的点更靠近光源
    CHECK(toMap(f, glm::vec3(1.0f, 5.0f, 2.0f)).z < m.z);
}
