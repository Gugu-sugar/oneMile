#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

#include "box/materials.h"

// T023 A6：程序化贴图——确定性、无缝平铺、法线是单位向量、法线方向和高度的坡度一致
namespace m = box::materials;

namespace {
constexpr int kN = 128;  // 测试用小图，Debug 下也快
constexpr float kTwoPi = 6.2831853f;

glm::vec3 decode(const gfx::Image& img, int x, int y) {
    const uint8_t* p = &img.data[(static_cast<size_t>(y) * img.width + x) * 3];
    return glm::vec3(p[0], p[1], p[2]) / 255.0f * 2.0f - 1.0f;
}
}  // namespace

TEST_CASE("程序化贴图：同一种子逐字节相同，换种子就不同") {
    const auto a = m::makeFoil(kN, 11u), b = m::makeFoil(kN, 11u), c = m::makeFoil(kN, 12u);
    CHECK(a.normal.data == b.normal.data);
    CHECK(a.roughness.data == b.roughness.data);
    CHECK(a.normal.data != c.normal.data);
    const auto p1 = m::makePaper(kN, 3u), p2 = m::makePaper(kN, 3u);
    CHECK(p1.albedo.data == p2.albedo.data);
}

TEST_CASE("程序化贴图：尺寸和通道数符合约定") {
    const m::MaterialImages all[] = {m::makeFoil(kN, 1u), m::makePorcelain(kN, 1u), m::makePaper(kN, 1u), m::makeFries(kN, 1u)};
    for (const auto& im : all) {
        CHECK(im.normal.valid());
        CHECK(im.normal.channels == 3);
        CHECK(im.roughness.valid());
        CHECK(im.roughness.channels == 1);
        CHECK(im.normal.width == kN);
    }
    CHECK_FALSE(all[0].albedo.valid());  // 铝箔没有颜色图（颜色 = 铝的 F0，着色器给）
    CHECK(all[1].albedo.channels == 3);
}

TEST_CASE("噪声在周期域里：平移一个周期结果不变") {
    for (float x : {0.1f, 1.7f, 3.3f})
        for (float y : {0.4f, 2.9f}) {
            CHECK(m::valueNoise(x + 8.0f, y, 8, 4, 5u) == doctest::Approx(m::valueNoise(x, y, 8, 4, 5u)).epsilon(1e-6));
            CHECK(m::valueNoise(x, y + 4.0f, 8, 4, 5u) == doctest::Approx(m::valueNoise(x, y, 8, 4, 5u)).epsilon(1e-6));
            CHECK(m::fbm(x + 6.0f, y + 6.0f, 6, 6, 3, 9u) == doctest::Approx(m::fbm(x, y, 6, 6, 3, 9u)).epsilon(1e-5));
        }
}

TEST_CASE("铝箔高度场能无缝平铺：跨接缝的跳变不比图内相邻像素的跳变大") {
    const std::vector<float> h = m::foilHeight(kN, 11u);
    auto at = [&](int x, int y) { return h[static_cast<size_t>(y) * kN + x]; };
    float inner = 0.0f, seamX = 0.0f, seamY = 0.0f;
    for (int y = 0; y < kN; ++y)
        for (int x = 0; x + 1 < kN; ++x) inner = std::max(inner, std::fabs(at(x + 1, y) - at(x, y)));
    for (int i = 0; i < kN; ++i) {
        seamX = std::max(seamX, std::fabs(at(0, i) - at(kN - 1, i)));  // 最右一列接回最左一列
        seamY = std::max(seamY, std::fabs(at(i, 0) - at(i, kN - 1)));  // 最上一行接回最下一行
    }
    CHECK(inner > 0.0f);
    CHECK(seamX <= inner);
    CHECK(seamY <= inner);
}

TEST_CASE("法线贴图：每个像素解码后长度为 1（误差 < 1%）") {
    const m::MaterialImages all[] = {m::makeFoil(kN, 2u), m::makePorcelain(kN, 2u), m::makePaper(kN, 2u), m::makeFries(kN, 2u)};
    for (const auto& im : all)
        for (int y = 0; y < kN; ++y)
            for (int x = 0; x < kN; ++x) {
                const float len = glm::length(decode(im.normal, x, y));
                REQUIRE(len == doctest::Approx(1.0f).epsilon(0.01));
            }
}

TEST_CASE("heightToNormal：正弦起伏的法线和解析解一致，坡朝上时法线往后倒") {
    // h(u) = A·sin(2πu)，∂h/∂u = 2πA·cos(2πu)；n ∝ (−∂h/∂u, 0, 1)
    const float A = 0.02f;
    std::vector<float> h(static_cast<size_t>(kN) * kN);
    for (int y = 0; y < kN; ++y)
        for (int x = 0; x < kN; ++x) h[static_cast<size_t>(y) * kN + x] = A * std::sin(kTwoPi * static_cast<float>(x) / kN);
    const gfx::Image n = m::heightToNormal(h, kN, 1.0f);
    for (int x : {0, 10, 32, 50, 64, 100}) {
        const float slope = kTwoPi * A * std::cos(kTwoPi * static_cast<float>(x) / kN);
        const glm::vec3 expect = glm::normalize(glm::vec3(-slope, 0.0f, 1.0f));
        const glm::vec3 got = decode(n, x, 7);
        CHECK(got.x == doctest::Approx(expect.x).epsilon(0.02).scale(1.0));
        CHECK(std::fabs(got.y) < 0.01f);  // v 方向是平的
    }
    CHECK(decode(n, 0, 0).x < 0.0f);  // u = 0 处往 +u 上坡 → 法线往 −u 倒
}

// ---- T023 第二版：保温袋铝膜（频谱合成）、粗糙度 mip 链 ----

TEST_CASE("fft2d：冲激的频谱处处为 1；正变换再逆变换回到原样") {
    constexpr int n = 16;
    std::vector<std::complex<double>> a(n * n, 0.0);
    a[0] = 1.0;
    m::fft2d(a, n, false);
    for (const auto& c : a) {
        CHECK(c.real() == doctest::Approx(1.0).epsilon(1e-12));
        CHECK(std::fabs(c.imag()) < 1e-12);
    }
    std::vector<std::complex<double>> b(n * n), orig;
    for (int i = 0; i < n * n; ++i) b[i] = std::complex<double>(std::sin(0.37 * i), std::cos(1.3 * i));
    orig = b;
    m::fft2d(b, n, false);
    m::fft2d(b, n, true);
    for (int i = 0; i < n * n; ++i) CHECK(std::abs(b[i] - orig[i]) < 1e-12);
}

TEST_CASE("保温袋铝膜：确定性、法线是单位向量、能无缝平铺") {
    m::BagFoilParams p;
    p.texMm = 64.0f;
    const auto a = m::makeBagFoil(kN, 11u, p), b = m::makeBagFoil(kN, 11u, p), c = m::makeBagFoil(kN, 12u, p);
    CHECK(a.normal.data == b.normal.data);
    CHECK(a.roughness.data == b.roughness.data);
    CHECK(a.normal.data != c.normal.data);
    CHECK_FALSE(a.albedo.valid());
    float inner = 0.0f, seam = 0.0f;
    for (int y = 0; y < kN; ++y)
        for (int x = 0; x < kN; ++x) {
            REQUIRE(glm::length(decode(a.normal, x, y)) == doctest::Approx(1.0f).epsilon(0.01));
            if (x + 1 < kN) inner = std::max(inner, glm::length(decode(a.normal, x + 1, y) - decode(a.normal, x, y)));
        }
    for (int i = 0; i < kN; ++i) seam = std::max(seam, glm::length(decode(a.normal, 0, i) - decode(a.normal, kN - 1, i)));
    CHECK(seam <= inner);
}

TEST_CASE("保温袋铝膜：竖肋的周期就是参数给的（逐行求 n.x 的功率谱，峰在 texMm / ribMm）") {
    m::BagFoilParams p;
    p.texMm = 128.0f;  // 128 像素 = 128 mm
    p.ribMm = 4.0f;    // → 每张图 32 个周期
    p.speckSlope = 0.0f;
    p.waveSlope = 0.0f;
    const auto img = m::makeBagFoil(kN, 5u, p);
    std::vector<double> spec(kN / 2 + 1, 0.0);
    for (int y = 0; y < kN; ++y) {
        std::vector<std::complex<double>> row(static_cast<size_t>(kN) * kN, 0.0);  // 只用第 0 行做一维变换
        for (int x = 0; x < kN; ++x) row[x] = decode(img.normal, x, y).x;
        // 二维 FFT 作用在「只有第 0 行非零」的数组上，每一行都等于第 0 行的一维 FFT
        m::fft2d(row, kN, false);
        for (int k = 1; k <= kN / 2; ++k) spec[k] += std::norm(row[k]);
    }
    const int peak = static_cast<int>(std::max_element(spec.begin() + 1, spec.end()) - spec.begin());
    CHECK(std::abs(peak - 32) <= 1);
    // 肋是竖的：沿 v 方向（列）基本不变 → n.y 的能量远小于 n.x
    double ex = 0.0, ey = 0.0;
    for (int y = 0; y < kN; ++y)
        for (int x = 0; x < kN; ++x) {
            const glm::vec3 nv = decode(img.normal, x, y);
            ex += nv.x * nv.x;
            ey += nv.y * nv.y;
        }
    CHECK(ey < 0.2 * ex);
}

TEST_CASE("粗糙度 mip 链：平的表面各级都等于原粗糙度；有褶皱时越往上越粗糙") {
    gfx::Image flat, rough;
    flat.width = flat.height = rough.width = rough.height = kN;
    flat.channels = 3;
    rough.channels = 1;
    flat.data.assign(static_cast<size_t>(kN) * kN * 3, 0);
    for (size_t i = 0; i < flat.data.size(); i += 3) {
        flat.data[i] = flat.data[i + 1] = 128;  // (0, 0, 1) 编码后 ≈ (128, 128, 255)
        flat.data[i + 2] = 255;
    }
    rough.data.assign(static_cast<size_t>(kN) * kN, 77);
    const auto mipsFlat = m::roughnessMips(flat, rough, 1.0f);
    REQUIRE(mipsFlat.size() == 7);  // 128 → 64, 32, …, 1
    CHECK(mipsFlat.back().width == 1);
    for (const auto& im : mipsFlat)
        for (uint8_t v : im.data) CHECK(std::abs(static_cast<int>(v) - 77) <= 1);

    m::BagFoilParams p;
    p.texMm = 64.0f;
    const auto foil = m::makeBagFoil(kN, 3u, p);
    const auto mips = m::roughnessMips(foil.normal, foil.roughness, 1.0f);
    auto mean = [](const gfx::Image& im) {
        double s = 0.0;
        for (uint8_t v : im.data) s += v;
        return s / static_cast<double>(im.data.size());
    };
    double prev = mean(foil.roughness);
    for (const auto& im : mips) {
        const double cur = mean(im);
        CHECK(cur >= prev - 1.0);  // 不会变光滑（允许 1/255 的取整）
        prev = cur;
    }
    CHECK(mean(mips.back()) > mean(foil.roughness) + 20.0);  // 整张平均下来，褶皱全变成了粗糙度
    // 法线强度 0 = 平的：mip 链不加粗
    const auto mips0 = m::roughnessMips(foil.normal, foil.roughness, 0.0f);
    CHECK(mean(mips0.back()) < mean(mips.back()));
}
