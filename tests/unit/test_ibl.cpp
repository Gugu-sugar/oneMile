#include <doctest/doctest.h>

#include <cmath>

#include "gfx/ibl.h"

// T020：IBL 预计算用到的纯函数（和 shaders/common/ibl.glsl、shaders/ibl/brdf_lut.frag 同一套公式）

TEST_CASE("cubemap：面上的坐标 → 方向 → 面和坐标，能原样换回来") {
    for (int face = 0; face < 6; ++face)
        for (float u : {0.1f, 0.5f, 0.83f})
            for (float v : {0.07f, 0.5f, 0.91f}) {
                int f2 = -1;
                float u2 = 0, v2 = 0;
                gfx::cubeFaceOf(gfx::cubeFaceDir(face, u, v), f2, u2, v2);
                CHECK(f2 == face);
                CHECK(u2 == doctest::Approx(u).epsilon(1e-5));
                CHECK(v2 == doctest::Approx(v).epsilon(1e-5));
            }
}

TEST_CASE("cubemap：每个面的中心朝向 +X −X +Y −Y +Z −Z（GL 的面顺序）") {
    const glm::vec3 axes[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    for (int face = 0; face < 6; ++face) {
        const glm::vec3 d = gfx::cubeFaceDir(face, 0.5f, 0.5f);
        CHECK(glm::length(d - axes[face]) < 1e-6f);
    }
    // GL 规范里 +Y 面的 t 轴朝 +Z：v 变大，方向往 +Z 偏
    CHECK(gfx::cubeFaceDir(2, 0.5f, 0.9f).z > 0.0f);
    // +Z 面的 t 轴朝 −Y：v 变大，方向往下偏（这是「cubemap 是上下颠倒的」那个约定）
    CHECK(gfx::cubeFaceDir(4, 0.5f, 0.9f).y < 0.0f);
}

TEST_CASE("Hammersley：第一维等间距，第二维是位倒序（0.5、0.25、0.75 …）") {
    CHECK(gfx::hammersley(0, 8) == glm::vec2(0.0f, 0.0f));
    CHECK(gfx::hammersley(1, 8).y == doctest::Approx(0.5f));
    CHECK(gfx::hammersley(2, 8).y == doctest::Approx(0.25f));
    CHECK(gfx::hammersley(3, 8).y == doctest::Approx(0.75f));
    CHECK(gfx::hammersley(4, 8).x == doctest::Approx(0.5f));
}

TEST_CASE("GGX 重要性采样：结果是单位向量、在法线这一侧；越光滑越贴近法线") {
    const glm::vec3 N = glm::normalize(glm::vec3(0.3f, 0.8f, -0.5f));
    float meanSmooth = 0.0f, meanRough = 0.0f;
    const int n = 256;
    for (int i = 0; i < n; ++i) {
        const glm::vec2 xi = gfx::hammersley(static_cast<uint32_t>(i), n);
        const glm::vec3 h1 = gfx::importanceSampleGgx(xi, N, 0.1f);
        const glm::vec3 h2 = gfx::importanceSampleGgx(xi, N, 0.9f);
        CHECK(glm::length(h1) == doctest::Approx(1.0f).epsilon(1e-4));
        CHECK(glm::dot(h1, N) > 0.0f);
        CHECK(glm::dot(h2, N) >= 0.0f);
        meanSmooth += glm::dot(h1, N);
        meanRough += glm::dot(h2, N);
    }
    CHECK(meanSmooth / n > 0.99f);
    CHECK(meanRough / n < meanSmooth / n);
}

TEST_CASE("BRDF 积分 (A, B)：有界、收敛、光滑表面正对着看反射率 ≈ F0") {
    for (float nv : {0.05f, 0.3f, 0.6f, 0.95f})
        for (float r : {0.05f, 0.3f, 0.6f, 1.0f}) {
            const glm::vec2 ab = gfx::integrateBrdf(nv, r, 1024);
            CAPTURE(nv);
            CAPTURE(r);
            CAPTURE(ab.x);
            CAPTURE(ab.y);
            CHECK(ab.x >= 0.0f);
            CHECK(ab.y >= 0.0f);
            CHECK(ab.x + ab.y <= 1.02f);  // 能量守恒：F0 = 1（全反射）时也不超过 1（蒙特卡洛留一点余量）
            // 收敛：样本数翻 4 倍，结果变化很小（Hammersley 序列的积分误差小；掠射角 N·V = 0.05 时最慢，约 1.2%）
            const glm::vec2 ab4 = gfx::integrateBrdf(nv, r, 4096);
            CHECK(std::abs(ab.x - ab4.x) < 0.02f);
            CHECK(std::abs(ab.y - ab4.y) < 0.02f);
            // Karis 2014 的解析拟合（T019 用的）只是粗略近似，光滑表面上偏低较多；这里只要求大致同一个量级
            const glm::vec2 k = gfx::envBrdfApprox(r, nv);
            CHECK(std::abs(ab.x - k.x) < 0.2f);
            CHECK(std::abs(ab.y - k.y) < 0.12f);
        }
    // 镜面、正对着看：F = F0 → A ≈ 1、B ≈ 0
    const glm::vec2 mirror = gfx::integrateBrdf(0.99f, 0.02f, 1024);
    CHECK(mirror.x == doctest::Approx(1.0f).epsilon(0.02));
    CHECK(mirror.y < 0.01f);
    // 越粗糙，总反射率（A + B）越低：光在微表面之间被挡掉了（G 项）
    const glm::vec2 smooth = gfx::integrateBrdf(0.5f, 0.2f, 1024), rough = gfx::integrateBrdf(0.5f, 1.0f, 1024);
    CHECK(rough.x + rough.y < smooth.x + smooth.y);
    // 越斜着看，菲涅耳越强：B（和 F0 无关、白给的那部分反射）越大
    CHECK(gfx::integrateBrdf(0.1f, 0.3f, 1024).y > gfx::integrateBrdf(0.9f, 0.3f, 1024).y);
}

TEST_CASE("箱口占朝上半球的比例：箱口越大、离得越近，比例越大；没有箱壁时是 1") {
    const glm::vec3 o(0.0f, -0.15f, 0.0f);
    const float f = gfx::openingFraction(o, 0.2f, 0.19f, 4096);
    CHECK(f > 0.0f);
    CHECK(f < 1.0f);
    CHECK(gfx::openingFraction(o, 0.3f, 0.19f, 4096) > f);   // 箱口更大
    CHECK(gfx::openingFraction(o, 0.2f, 0.10f, 4096) > f);   // 箱口更近
    CHECK(gfx::openingFraction(o, 1e6f, 0.19f, 4096) == doctest::Approx(1.0f).epsilon(1e-3));
    // 解析对照：无限大平面上正方形开口在正上方很远时，比例 ≈ 投影面积 / (π·距离²)
    const float d = 100.0f, a = 1.0f;
    const float far = gfx::openingFraction(glm::vec3(0.0f), a, d, 1 << 16);
    CHECK(far == doctest::Approx((2 * a) * (2 * a) / (3.14159265f * d * d)).epsilon(0.25));
}
