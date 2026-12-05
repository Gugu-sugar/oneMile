#pragma once
#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

// T019：颜色空间和色调映射（CPU 版）。
//
// 着色器里有一份完全相同的公式（shaders/common/color.glsl、shaders/post/tonemap.frag）。
// CPU 版有两个用处：① uniform 颜色在上传前解码成线性；② 单元测试能检查曲线的性质。
// 原理见 docs/algorithms/pbr-tonemap.md。
namespace gfx {

// ---- sRGB ↔ 线性（IEC 61966-2-1 的分段公式）----
// 显示器的「亮度 ∝ 信号^2.2」左右，所以存在 8 位图片和 tuning 里的颜色是「编码过的」数值（sRGB）：
// 0.5 的灰在屏幕上只有约 21% 的亮度。光照是能量的加法和乘法，必须在线性空间（和光的能量成正比）里算，
// 算完再编码回去给显示器。暗部那一小段是直线（斜率 12.92），避免 0 附近的斜率无穷大。
inline float srgbToLinear(float c) {
    return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
}
inline float linearToSrgb(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return c <= 0.0031308f ? c * 12.92f : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}
inline glm::vec3 srgbToLinear(const glm::vec3& c) { return {srgbToLinear(c.r), srgbToLinear(c.g), srgbToLinear(c.b)}; }
inline glm::vec3 linearToSrgb(const glm::vec3& c) { return {linearToSrgb(c.r), linearToSrgb(c.g), linearToSrgb(c.b)}; }

// ---- 色调映射：HDR 亮度 [0, ∞) → 屏幕 [0, 1] ----
// Reinhard：x / (1 + x)。暗处几乎不变（x ≪ 1 时 ≈ x），亮处慢慢逼近 1，永远到不了，所以亮处不会一片死白，
// 但整体偏灰、对比度低。
inline glm::vec3 tonemapReinhard(const glm::vec3& c) { return c / (glm::vec3(1.0f) + c); }

// ACES（Stephen Hill 的拟合，BakingLab，MIT）：电影工业标准 ACES 的 RRT + ODT 两步，
// 先用矩阵转到 ACES 的工作色彩空间，在那里对每个通道套一条有理函数「S 形曲线」（暗部压一点、中间提对比、
// 亮部柔和地卷到 1），再转回 sRGB 的线性空间。比单纯的 Reinhard 对比度高，亮处的颜色会向白色「褪色」，
// 像胶片过曝那样，而不是保持饱和的纯色。输入、输出都是线性的，输出还要再做 sRGB 编码。
inline glm::vec3 tonemapAces(const glm::vec3& c) {
    // glm 的 mat3 按列存，这里按行写出来再转置，和 Hill 原文的行优先写法一一对应
    const glm::mat3 in = glm::transpose(glm::mat3(0.59719f, 0.35458f, 0.04823f,  //
                                                  0.07600f, 0.90834f, 0.01566f,  //
                                                  0.02840f, 0.13383f, 0.83777f));
    const glm::mat3 out = glm::transpose(glm::mat3(1.60475f, -0.53108f, -0.07367f,  //
                                                   -0.10208f, 1.10813f, -0.00605f,  //
                                                   -0.00327f, -0.07276f, 1.07602f));
    const glm::vec3 v = in * c;
    const glm::vec3 a = v * (v + 0.0245786f) - 0.000090537f;
    const glm::vec3 b = v * (0.983729f * v + 0.4329510f) + 0.238081f;
    return glm::clamp(out * (a / b), 0.0f, 1.0f);
}

// 完整的输出链路：曝光 → 色调曲线 → sRGB 编码。mode：0 不映射（直接截断到 1）、1 Reinhard、2 ACES
inline glm::vec3 tonemap(const glm::vec3& hdr, float exposure, int mode) {
    const glm::vec3 c = hdr * exposure;
    glm::vec3 m = mode == 1 ? tonemapReinhard(c) : mode == 2 ? tonemapAces(c) : glm::clamp(c, 0.0f, 1.0f);
    return linearToSrgb(m);
}

}  // namespace gfx
