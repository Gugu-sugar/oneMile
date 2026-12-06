#version 450 core
// 实例化版本的 lambert.frag（T010；T019 起是 PBR）：Cook-Torrance + 半球环境光 + 指数雾，颜色来自实例数据。
// 材质（粗糙度、金属度）是 uniform：一次 draw call 一种材质（D012：城市不用贴图）。
// uOverrideAlpha > 0 时整体换成 uOverrideColor、透明度 uOverrideAlpha（俯视调试视图里标出被剔除的楼房；光柱）。
// uUnlit > 0.5 时是自发光（T015 亮着的灯格、T016 刹车灯）：不算光照、不加雾。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;  // 线性
out vec4 fragColor;

uniform vec3 uOverrideColor;  // sRGB
uniform float uOverrideAlpha;
// = 1 时自发光：输出 颜色 × uEmissive（T019：HDR 里可以比 1 亮，W5 的泛光会让它们发光）。
// 默认 0（没设过的 uniform 是 0），其他物体的画法不变
uniform float uUnlit;
uniform float uEmissive;
// T016：= 1 时双面光照（dream car 的曲面片法线有的朝里，原作业用 GL_LIGHT_MODEL_TWO_SIDE）：
// 法线背对相机时翻过来。默认 0，其他物体不变
uniform float uTwoSided;

void main() {
    if (uShadowPass > 0.5) return;  // T021：画阴影图时只要深度
    if (uUnlit > 0.5) {
        fragColor = vec4(vColor * uEmissive, 1.0);
        return;
    }
    vec3 n = normalize(vNormal);
    vec3 v = normalize(uCamPos - vWorldPos);
    if (uTwoSided > 0.5 && dot(n, v) < 0.0) n = -n;
    vec3 albedo = uOverrideAlpha > 0.0 ? srgbToLinear(uOverrideColor) : vColor;
    vec3 color = shadePbr(albedo, uRoughness, uMetallic, n, v, sunShadow(vWorldPos, n, uLightDir));
    fragColor = vec4(applyFog(color, vWorldPos), uOverrideAlpha > 0.0 ? uOverrideAlpha : 1.0);
}
