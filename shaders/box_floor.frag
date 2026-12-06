#version 450 core
// 保温箱箱底：PBR 光照（T019），再按湿痕纹理改变表面的材质（tech-spec §4.3）。
// 湿的表面看起来更暗：水填平了表面的微小凹凸，进入材质的光更难散射出来 → 反照率变小；
// 同时更光滑 → 粗糙度变小，高光变得又小又亮。T008 用「变暗 + 额外加一块 Blinn-Phong 高光」模拟，
// T019 起直接改 PBR 的两个参数：albedo 和 roughness，高光由 Cook-Torrance 自然算出来。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

layout(binding = 0) uniform sampler2D uStain;  // 液膜厚度 mm（R16F）

uniform vec3 uColor;        // 箱底颜色（sRGB）
uniform vec3 uSoupColor;    // 汤色（sRGB）
uniform float uHalfWidth;   // 箱底半宽 m
uniform float uSaturate;    // 液膜厚度达到它时湿度约 63%（mm）
uniform float uDarken;      // 全湿时 albedo 乘以它
uniform float uTint;        // 全湿时混入多少汤色
uniform float uWetRough;    // 全湿时的粗糙度（干的是 uRoughness）

// 值噪声：让湿痕的边缘不是完美的高斯轮廓，更像液体在粗糙表面上浸开
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}

void main() {
    vec3 n = normalize(vNormal);
    float wet = 0.0;
    if (n.y > 0.5) {  // 只有朝上的面（箱底顶面）会湿
        vec2 uv = vWorldPos.xz / (2.0 * uHalfWidth) + 0.5;
        float film = texture(uStain, uv).r;
        float grain = 0.5 * noise(vWorldPos.xz * 90.0) + 0.5 * noise(vWorldPos.xz * 260.0);
        wet = 1.0 - exp(-film * (0.55 + 0.9 * grain) / max(uSaturate, 1e-3));
    }

    // 颜色的混合在 sRGB 里做（和 T008 调参时看到的一样），混完再解码
    vec3 albedo = mix(uColor, uColor * uDarken, wet);
    albedo = mix(albedo, albedo * uSoupColor * 1.6, uTint * wet);
    float rough = mix(uRoughness, uWetRough, wet);

    vec3 v = normalize(uCamPos - vWorldPos);
    // T021：碗、纸盒、薯条、箱壁投在箱底的影子（主灯）；补光灯不投影子，把影子里提亮一点
    vec3 lin = srgbToLinear(albedo);
    vec3 color = shadePbr(lin, rough, uMetallic, n, v, sunShadow(vWorldPos, n, uLightDir));
    if (hasFill()) color += fillPbr(lin, rough, uMetallic, n, v);
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
