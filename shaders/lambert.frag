#version 450 core
// 单个物体的着色（名字沿用 T003 的 lambert，T019 起是 PBR）：Cook-Torrance + 半球环境光 + 指数雾。
// 课上的 Phong 模型是「漫反射 + 高光 + 环境光」三项相加；这里还是这三项，只是每一项换成了有物理依据的公式，
// 见 shaders/common/pbr.glsl 和 docs/algorithms/pbr-tonemap.md。
#include "common/color.glsl"
#include "common/pbr.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;  // 物体颜色（反照率，sRGB，D077：在这里解码成线性）

void main() {
    vec3 n = normalize(vNormal);  // 插值后的法线长度不再是 1，要重新归一化
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 color = shadePbr(srgbToLinear(uColor), uRoughness, uMetallic, n, v);
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
