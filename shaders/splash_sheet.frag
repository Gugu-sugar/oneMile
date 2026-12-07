#version 450 core
// 液膜（T022，D086）：双面的薄膜，背面朝相机时把法线翻过来，再和汤面、液滴一样走 PBR。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;  // 汤的颜色（sRGB）

void main() {
    if (uShadowPass > 0.5) return;
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 n = normalize(vNormal);
    if (dot(n, v) < 0.0) n = -n;  // 膜没有厚度，两面都能看见：法线朝着看它的那一面
    vec3 albedo = srgbToLinear(uColor);
    vec3 color = shadePbr(albedo, uRoughness, 0.0, n, v, sunShadow(vWorldPos, n, uLightDir));
    if (hasFill()) color += fillPbr(albedo, uRoughness, 0.0, n, v);
    fragColor = vec4(color, 1.0);
}
