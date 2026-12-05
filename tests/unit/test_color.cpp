// T019：颜色空间、色调曲线、着色器 #include 展开
#include <doctest/doctest.h>

#include <map>

#include "gfx/color.h"
#include "gfx/shader.h"

TEST_CASE("sRGB：往返不变，端点和中灰正确") {
    for (int i = 0; i <= 255; ++i) {
        const float c = static_cast<float>(i) / 255.0f;
        CHECK(gfx::linearToSrgb(gfx::srgbToLinear(c)) == doctest::Approx(c).epsilon(1e-5));
    }
    CHECK(gfx::srgbToLinear(0.0f) == 0.0f);
    CHECK(gfx::srgbToLinear(1.0f) == doctest::Approx(1.0f));
    // 屏幕上的「中灰」0.5 只有约 21.4% 的能量；反过来 18% 的反射率（摄影里的中灰）编码后约 0.46
    CHECK(gfx::srgbToLinear(0.5f) == doctest::Approx(0.2140f).epsilon(1e-3));
    CHECK(gfx::linearToSrgb(0.18f) == doctest::Approx(0.4614f).epsilon(1e-3));
    // 分段点两侧连续
    CHECK(gfx::srgbToLinear(0.04045f) == doctest::Approx(gfx::srgbToLinear(0.04046f)).epsilon(1e-3));
}

TEST_CASE("色调曲线：单调、有界、暗部近似不变") {
    for (int mode = 1; mode <= 2; ++mode) {
        float prev = -1.0f;
        for (float x = 0.0f; x < 100.0f; x = x * 1.1f + 0.001f) {
            const glm::vec3 y = gfx::tonemap(glm::vec3(x), 1.0f, mode);
            CHECK(y.r >= prev);  // 越亮的输入，输出不会更暗
            CHECK(y.r <= 1.0f);
            CHECK(y.r >= 0.0f);
            prev = y.r;
        }
        // 再亮也只是逼近 1（编码后），不会超出屏幕
        CHECK(gfx::tonemap(glm::vec3(1e4f), 1.0f, mode).r <= 1.0f);
    }
    // Reinhard 在暗处 ≈ 原样：x = 0.01 → 0.0099
    CHECK(gfx::tonemapReinhard(glm::vec3(0.01f)).r == doctest::Approx(0.01f / 1.01f));
    // 不映射：超过 1 的直接截断（这就是「一片死白」）
    // （1.055·1 − 0.055 在 float 里不是精确的 1，所以用 Approx）
    CHECK(gfx::tonemap(glm::vec3(3.0f), 1.0f, 0).r == doctest::Approx(1.0f));
    CHECK(gfx::tonemap(glm::vec3(1.5f), 1.0f, 0).r == doctest::Approx(1.0f));
    // ACES：亮度 1.5 和 3 还分得开（还有层次），不映射时两个都是 1
    CHECK(gfx::tonemap(glm::vec3(3.0f), 1.0f, 2).r > gfx::tonemap(glm::vec3(1.5f), 1.0f, 2).r + 0.02f);
}

TEST_CASE("ACES：灰色保持灰色，饱和的亮色向白色褪") {
    const glm::vec3 g = gfx::tonemapAces(glm::vec3(0.5f));
    CHECK(g.r == doctest::Approx(g.g).epsilon(1e-3));
    CHECK(g.g == doctest::Approx(g.b).epsilon(1e-3));
    // 很亮的纯红：输出的绿、蓝通道 > 0（褪色），而截断只会给出 (1, 0, 0)
    const glm::vec3 red = gfx::tonemapAces(glm::vec3(20.0f, 0.0f, 0.0f));
    CHECK(red.r > 0.9f);
    CHECK(red.g > 0.0f);
}

TEST_CASE("着色器 #include：展开一层，#line 对回原文件") {
    std::map<std::string, std::string> fs = {
        {"shaders/common/a.glsl", "float a() { return 1.0; }\nfloat a2() { return 2.0; }\n"},
        {"shaders/common/nested.glsl", "#include \"common/a.glsl\"\n"},
    };
    const auto read = [&](const std::string& p, std::string& out) {
        auto it = fs.find(p);
        if (it == fs.end()) return false;
        out = it->second;
        return true;
    };
    std::string out, err;
    std::vector<std::string> files{"shaders/x.frag"};
    REQUIRE(gfx::expandIncludes("#version 450 core\n#include \"common/a.glsl\"\nvoid main() {}\n", read, out, files, err));
    CHECK(out ==
          "#version 450 core\n"
          "#line 1 1\n"
          "float a() { return 1.0; }\nfloat a2() { return 2.0; }\n"
          "#line 3 0\n"
          "void main() {}\n");
    REQUIRE(files.size() == 2);
    CHECK(files[1] == "shaders/common/a.glsl");

    // 报错的源串号 1 → 被包含的文件
    CHECK(gfx::formatShaderLog(files, "1(2) : error C0000: x\n") == "shaders/common/a.glsl:2: error C0000: x\n");
    CHECK(gfx::formatShaderLog(files, "ERROR: 0:3: y\n") == "shaders/x.frag:3: ERROR: y\n");

    // 读不到、嵌套都报错
    std::vector<std::string> f2{"x"};
    CHECK_FALSE(gfx::expandIncludes("#include \"common/missing.glsl\"\n", read, out, f2, err));
    CHECK(err.find("missing") != std::string::npos);
    CHECK_FALSE(gfx::expandIncludes("#include \"common/nested.glsl\"\n", read, out, f2, err));
    CHECK(err.find("一层") != std::string::npos);

    // 没有 include 的源码原样输出（只统一了行尾）
    std::vector<std::string> f3{"x"};
    REQUIRE(gfx::expandIncludes("a\r\nb\n", read, out, f3, err));
    CHECK(out == "a\nb\n");
}
