#include <doctest/doctest.h>

#include <cmath>

#include "gfx/dreamcar/dream_car.h"

TEST_CASE("dream car：移植后尺寸、三角形数、法线（T016，D060 ⑪）") {
    const gfx::DreamCarModel m = gfx::buildDreamCar(8, 0.75f);
    const glm::vec3 size = m.boundsMax - m.boundsMin;
    MESSAGE("细分 8：", m.triangles, " 个三角形；尺寸 宽 ", size.x, " × 高 ", size.y, " × 长 ", size.z, " m");
    // 原作业车长 6（−3 … 3，加前唇 3.06）、轮子底在 y = 0；缩放 0.75
    CHECK(size.z == doctest::Approx(4.5).epsilon(0.05));
    CHECK(size.x == doctest::Approx(2.235).epsilon(0.02));  // 后视镜壳伸到 ±(1.37 + 0.12)；车身本身 ±1.31 × 0.75 ≈ 1.97 m
    CHECK(m.boundsMin.y == doctest::Approx(0.0).epsilon(0.01));
    CHECK(m.boundsMax.z > 0.0f);  // 车头朝 −Z：车尾（+Z）也有东西
    CHECK(m.lampCenter[0].z > 2.0f);  // 尾灯在车尾（+Z）
    CHECK(m.lampCenter[0].x < 0.0f);
    CHECK(m.lampCenter[1].x > 0.0f);
    CHECK(m.triangles < 8000);
    CHECK_FALSE(m.paintI.empty());
    CHECK_FALSE(m.glassI.empty());
    CHECK_FALSE(m.blackI.empty());
    for (const auto* vs : {&m.paintV, &m.glassV, &m.blackV})
        for (const gfx::Vertex& v : *vs) REQUIRE(std::abs(glm::length(v.normal) - 1.0f) < 1e-3f);
    const gfx::DreamCarModel hi = gfx::buildDreamCar(24, 0.75f);
    MESSAGE("细分 24（原作业默认）：", hi.triangles, " 个三角形");
}
