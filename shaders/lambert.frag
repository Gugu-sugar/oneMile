#version 450 core
// 单个物体的着色（名字沿用 T003 的 lambert，T019 起是 PBR）：Cook-Torrance + 半球环境光 + 指数雾。
// 课上的 Phong 模型是「漫反射 + 高光 + 环境光」三项相加；这里还是这三项，只是每一项换成了有物理依据的公式，
// 见 shaders/common/pbr.glsl 和 docs/algorithms/pbr-tonemap.md。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;  // 物体颜色（反照率，sRGB，D077：在这里解码成线性）

void main() {
    if (uShadowPass > 0.5) return;  // T021：画阴影图时只要深度
    vec3 n = normalize(vNormal);  // 插值后的法线长度不再是 1，要重新归一化
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 albedo = srgbToLinear(uColor);
    vec3 color = shadePbr(albedo, uRoughness, uMetallic, n, v, sunShadow(vWorldPos, n, uLightDir));
    // T021：保温箱里另有一盏补光灯（不投影子）；城市里没有，这一句整个跳过
    if (hasFill()) color += fillPbr(albedo, uRoughness, uMetallic, n, v);
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
