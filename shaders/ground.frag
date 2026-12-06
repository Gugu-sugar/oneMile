#version 450 core
// 地面：不用贴图，在片元着色器里按世界坐标「算」出网格线（程序化纹理）。
// 每米一条细线，每 10 米一条粗线，便于用眼睛估计车速和距离。T019 起光照是 PBR（common/pbr.glsl）。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;        // 地面底色（sRGB）
uniform vec3 uLineColor;    // 网格线颜色（sRGB）

// 离最近网格线有多远，以「像素」为单位。fwidth(p) 是相邻像素之间 p 变化了多少，
// 用它做分母，线宽在屏幕上就恒定为约 1 像素，远处也不会闪烁成一片（一种简易抗锯齿）。
float gridLine(vec2 p, float spacing) {
    vec2 q = p / spacing;
    vec2 d = abs(fract(q - 0.5) - 0.5) / fwidth(q);
    return 1.0 - clamp(min(d.x, d.y), 0.0, 1.0);
}

void main() {
    if (uShadowPass > 0.5) return;  // T021（地面平时不画进阴影图，这里只是保险）
    vec2 p = vWorldPos.xz;
    float minor = gridLine(p, 1.0) * 0.35;
    float major = gridLine(p, 10.0);
    vec3 albedo = srgbToLinear(mix(uColor, uLineColor, max(minor, major)));

    vec3 n = normalize(vNormal);
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 color = shadePbr(albedo, uRoughness, uMetallic, n, v, sunShadow(vWorldPos, n, uLightDir));
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
