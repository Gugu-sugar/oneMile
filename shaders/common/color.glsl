// T019：颜色空间和色调曲线。和 src/gfx/color.h 是同一套公式（那边有单元测试），改一边要同步另一边。
// 用法：在着色器里 #include "common/color.glsl"（放在 #version 之后）。

// sRGB → 线性（IEC 61966-2-1）。tuning 和代码里的颜色都是「屏幕上看起来的颜色」（sRGB，D077），
// 参与光照计算前要先解码成和光能量成正比的线性值。
vec3 srgbToLinear(vec3 c) {
    vec3 lo = c / 12.92;
    vec3 hi = pow((c + 0.055) / 1.055, vec3(2.4));
    return mix(hi, lo, vec3(lessThanEqual(c, vec3(0.04045))));
}

// 线性 → sRGB：最后一步，给显示器
vec3 linearToSrgb(vec3 c) {
    c = clamp(c, 0.0, 1.0);
    vec3 lo = c * 12.92;
    vec3 hi = 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055;
    return mix(hi, lo, vec3(lessThanEqual(c, vec3(0.0031308))));
}

// Reinhard：x / (1 + x)，亮处逼近 1 但到不了
vec3 tonemapReinhard(vec3 c) { return c / (1.0 + c); }

// ACES（Stephen Hill 的 RRT + ODT 拟合）：转到 ACES 色彩空间 → 每通道一条 S 形有理函数 → 转回。
// GLSL 的 mat3 构造函数按列填，所以这里写的是 Hill 原文行优先矩阵的转置
vec3 tonemapAces(vec3 c) {
    const mat3 inM = mat3(0.59719, 0.07600, 0.02840,
                          0.35458, 0.90834, 0.13383,
                          0.04823, 0.01566, 0.83777);
    const mat3 outM = mat3( 1.60475, -0.10208, -0.00327,
                           -0.53108,  1.10813, -0.07276,
                           -0.07367, -0.00605,  1.07602);
    vec3 v = inM * c;
    vec3 a = v * (v + 0.0245786) - 0.000090537;
    vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081;
    return clamp(outM * (a / b), 0.0, 1.0);
}
