#version 450 core
// 箱内固体的材质（T023）：同一套 Cook-Torrance（pbr.glsl），但颜色、粗糙度、法线逐像素从贴图里读。
// 贴图有两个来源（boxmat.source）：程序化生成（src/box/materials.cpp）或 CC0 照片素材（assets/textures/），
// 这个着色器不区分来源，C++ 绑哪套图就用哪套。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"
#include "common/material.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vObjPos;
in vec3 vObjNormal;
out vec4 fragColor;

uniform float uMaterial;     // 0 铝箔、1 瓷、2 纸盒、3 薯条、4 煎饺
uniform float uObjSpace;     // 1 = 在物体坐标里贴图（薯条），0 = 在箱子坐标里贴（箱壁、碗、纸盒都不动）
uniform mat4 uNormalMat;     // 物体 → 箱子坐标的法线矩阵，取左上 3×3（只在 uObjSpace = 1 时用）
uniform vec3 uColor;         // 基础颜色（sRGB）：铝的 F0、瓷的白、纸盒印刷的底色、这一根薯条的颜色
// 瓷碗的色带（按高度）
uniform vec3 uBandColor;
uniform float uBandY;        // 色带中心的高度（箱子坐标 y）
uniform float uBandHalf;     // 色带半宽 m
// 纸盒：外面印花（底色 uColor + 竖条纹），里面是白纸
uniform vec3 uStripeColor;
uniform vec3 uInsideColor;
uniform vec3 uTrayCenter;
uniform float uStripePeriod;  // 条纹周期 m
uniform float uStripeDuty;    // 条纹占周期的比例
// T024：薯条桶是曲面，条纹按绕桶中轴（过 uTrayCenter 的竖线）的角度排，一圈正好 uStripeCount 条（整数，接缝对得上）
uniform float uTrayRound;     // 1 = 薯条桶，0 = 方纸盒（按面的水平方向排）
uniform float uStripeCount;
// 薯条：两头炸得更深
uniform float uHalfLen;       // 圆柱段半长 m
uniform float uTipDark;       // 最尖端的颜色倍数
// 铝箔的金属度（boxmat.foil_metal）：1 = 纯金属；小一些就掺进漫反射，金属感弱
uniform float uFoilMetal;
// T026 修订：煎饺（底面 z = +uDumplingR 煎成金黄焦脆，往上渐变到熟面皮，顶部褶脊微白）
uniform vec3 uSearColor;
uniform float uDumplingR;

void main() {
    if (uShadowPass > 0.5) return;  // T021：画阴影图时只要深度

    bool obj = uObjSpace > 0.5;
    vec3 p = obj ? vObjPos : vWorldPos;
    vec3 ng = normalize(obj ? vObjNormal : vNormal);  // 几何法线（贴图坐标系里）
    vec3 w = triWeights(ng);
    vec3 n = triNormal(p, ng, w);
    if (obj) n = normalize(mat3(uNormalMat) * n);
    vec3 nGeomWorld = normalize(vNormal);
    // 法线贴图把法线掰得背对相机时（掠射角）会出黑边：往几何法线拉回一点
    vec3 v = normalize(uCamPos - vWorldPos);
    if (dot(n, v) < 0.0) n = normalize(n - 1.01 * dot(n, v) * v);

    float rough = triRough(p, w);
    vec3 albedo;
    float metallic = 0.0;
    int m = int(uMaterial + 0.5);
    if (m == 0) {
        // 铝箔：金属，F0 就是「颜色」——铝在可见光下反射率约 0.91–0.92，几乎不带色。
        // 金属度 uFoilMetal < 1 时按「金属 + 一点漫反射」混合：保温袋铝膜极薄、表面有比贴图还细的起伏，
        // 把一部分光散成漫反射，看起来比镜面铝箔更亮、更「哑」
        albedo = srgbToLinear(uColor);
        metallic = uFoilMetal;
    } else if (m == 1) {
        albedo = srgbToLinear(uColor) * triAlbedo(p, w);
        // 碗沿下的一圈色带（釉下彩）：边缘用 fwidth 抗锯齿
        float d = abs(vWorldPos.y - uBandY);
        float aa = fwidth(vWorldPos.y) + 1e-5;
        float band = 1.0 - smoothstep(uBandHalf - aa, uBandHalf + aa, d);
        albedo = mix(albedo, srgbToLinear(uBandColor), band);
    } else if (m == 2) {
        vec3 paper = triAlbedo(p, w);
        // 朝向盒子中心的面是里面（白纸），背对的是外面（印花）
        bool inside = dot(nGeomWorld, vWorldPos - uTrayCenter) < 0.0;
        vec3 print = srgbToLinear(uColor);
        if (!inside && abs(nGeomWorld.y) < 0.5) {
            // 竖条纹：沿着这个面的水平方向（±x 面用 z，±z 面用 x）
            float s = abs(nGeomWorld.x) > 0.5 ? vWorldPos.z : vWorldPos.x;
            float ds = fwidth(s / uStripePeriod);
            if (uTrayRound > 0.5) {
                // 角度 → 条纹坐标。atan 在 ±π 处跳变，那里的 fwidth 会很大：再算一个转了半圈的角度，取两者导数小的那个
                vec2 d = vWorldPos.xz - uTrayCenter.xz;
                float k = uStripeCount / 6.28318531;
                float a1 = atan(d.y, d.x) * k, a2 = atan(-d.y, -d.x) * k;
                s = a1 * uStripePeriod;
                ds = min(fwidth(a1), fwidth(a2));
            }
            float f = fract(s / uStripePeriod);
            float aa = ds + 1e-5;
            float stripe = smoothstep(0.0, aa, f) * (1.0 - smoothstep(uStripeDuty - aa, uStripeDuty, f));
            print = mix(print, srgbToLinear(uStripeColor), stripe);
        }
        albedo = (inside ? srgbToLinear(uInsideColor) : print) * paper;
    } else if (m == 3) {
        albedo = srgbToLinear(uColor) * triAlbedo(p, w);
        float t = abs(vObjPos.y) / max(uHalfLen, 1e-4);
        albedo *= mix(1.0, uTipDark, smoothstep(0.7, 1.2, t));
    } else {
        // 煎饺：本体 +z 朝下是平的锅贴焦底，h = uDumplingR - vObjPos.z 是离底面的高度
        float h = uDumplingR - vObjPos.z;
        vec3 tex = triAlbedo(p, w);
        float sear = 1.0 - smoothstep(0.0010, 0.0068 + 0.0022 * (tex.r - 0.92), h);
        float crest = smoothstep(0.0090, 0.0138, h);
        vec3 dough = srgbToLinear(uColor) * mix(vec3(1.0), tex, 0.35);
        vec3 seared = srgbToLinear(uSearColor) * tex;
        vec3 ridge = srgbToLinear(min(uColor * 1.07, vec3(0.99)));
        albedo = mix(dough, seared, sear * 0.88);
        albedo = mix(albedo, ridge, crest * 0.48);
        rough = clamp(0.45 + 0.28 * crest + 0.14 * sear, 0.30, 0.88);
    }

    vec3 color = shadePbr(albedo, rough, metallic, n, v, sunShadow(vWorldPos, nGeomWorld, uLightDir));
    if (hasFill()) color += fillPbr(albedo, rough, metallic, n, v);
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
