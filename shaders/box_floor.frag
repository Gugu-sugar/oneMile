#version 450 core
// 保温箱箱底：PBR 光照（T019），再按湿痕纹理改变表面的材质（tech-spec §4.3）。
// 湿的表面看起来更暗：水填平了表面的微小凹凸，进入材质的光更难散射出来 → 反照率变小；
// 同时更光滑 → 粗糙度变小，高光变得又小又亮。T008 用「变暗 + 额外加一块 Blinn-Phong 高光」模拟，
// T019 起直接改 PBR 的两个参数：albedo 和 roughness，高光由 Cook-Torrance 自然算出来。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"
// T023：铝箔（三平面映射 + 法线贴图）
#include "common/material.glsl"
// T025 A：液膜着色和碗里的汤共用 liquidSpec、liquidAbsorption
#include "common/liquid.glsl"

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

layout(binding = 0) uniform sampler2D uStain;  // 液膜厚度 mm（R16F）：落点累积（T008 / T022）
layout(binding = 4) uniform sampler2D uFlow;   // T025：流动之后的液膜 RG32F（96²）：r = 水深 mm，g = 箱底起伏 b mm
uniform float uFlowOn;                         // 1 = 用流动网格
// T025 A：液膜着色（uShade = 0 时用下面 T008–T023 的「变暗 + 变光滑」）
uniform float uShade;
uniform float uClarity;     // 汤的清澈度 m（soup.clarity_mm），和碗里同一个
uniform float uScatter;     // 被吸收的光按汤色散射回来的比例（splash.ssfr_scatter），和碗里的 SSFR 同一个
uniform float uFilmRough;   // 液面粗糙度（stain.film_rough）
uniform float uEdgeMm;      // 接触线：液膜厚度过了它才算「盖上了一层汤」（stain.edge_mm）
uniform float uResidue;     // 薄膜里溶着的油和汤料：越大，只剩薄膜的地方颜色越明显（stain.residue）
uniform float uFlatten;     // 汤填平铝箔褶皱的程度（stain.film_flatten）：积水里看到的铝箔更平、闪点更少

uniform vec3 uColor;        // 箱底颜色（sRGB）
uniform vec3 uSoupColor;    // 汤色（sRGB）
uniform float uHalfWidth;   // 箱底半宽 m
uniform float uSaturate;    // 液膜厚度达到它时湿度约 63%（mm）
uniform float uDarken;      // 全湿时 albedo 乘以它
uniform float uTint;        // 全湿时混入多少汤色
uniform float uWetRough;    // 全湿时的粗糙度（干的是 uRoughness）
// T023：箱底铺铝箔（uFoil = 1）。湿的地方是盖在铝箔上的一层汤膜：膜越厚，越像汤（非金属、汤色）、越平（填平了褶皱）
uniform float uFoil;
uniform vec3 uFoilColor;    // 铝的 F0（sRGB）
uniform float uWetCover;    // 全湿时汤膜盖住铝箔的程度 0..1
uniform float uFoilMetal;   // 铝箔的金属度（boxmat.foil_metal）

// 值噪声：让湿痕的边缘不是完美的高斯轮廓，更像液体在粗糙表面上浸开
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}

// 液膜：(水深 mm, 箱底起伏 mm)。流动关着时只有落点纹理（单通道，起伏为 0）
vec2 filmAt(vec2 uv) {
    return uFlowOn > 0.5 ? texture(uFlow, uv).rg : vec2(texture(uStain, uv).r, 0.0);
}

// ---- T025 A：液膜着色 ----
// 箱底 = 铝箔（干的样子照旧算）上面盖一层透明的汤：
//   颜色 = (1 − F)·[铝箔 × 透过率 T + 汤色 × 光照 × (1 − T) × 散射] + 液面反射
// T = exp(−σ·路程)：光从上面进来、穿过液膜照到铝箔、再穿回来到相机，路程 ≈ h·(1 + 1/cosθt)
// 液面法线来自液面高度 η = b + h 的梯度：一摊汤内部液面是平的，边缘那一圈往下弯（弯月面），接住高光
void shadeFilm(vec3 n) {
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 lin = srgbToLinear(uColor);
    float metallic = uMetallic, rough = uRoughness;
    vec3 ns = n;
    vec2 uv = vWorldPos.xz / (2.0 * uHalfWidth) + 0.5;
    bool top = n.y > 0.5;  // 只有朝上的面（箱底顶面）会湿
    vec2 hb = top ? filmAt(uv) : vec2(0.0);
    vec3 nBase = n;
    if (top && uFlowOn > 0.5) {
        // 箱底起伏（T025 B 的 b）也让干的铝箔稍微有点起伏
        vec2 texel = 1.0 / vec2(textureSize(uFlow, 0));
        float cell = 2.0 * uHalfWidth * texel.x;  // 一格多宽 m
        float gx = (filmAt(uv + vec2(texel.x, 0)).g - filmAt(uv - vec2(texel.x, 0)).g) * 1e-3 / (2.0 * cell);
        float gz = (filmAt(uv + vec2(0, texel.y)).g - filmAt(uv - vec2(0, texel.y)).g) * 1e-3 / (2.0 * cell);
        nBase = normalize(vec3(-gx, 1.0, -gz));
    }
    if (uFoil > 0.5) {
        vec3 w = triWeights(n);
        ns = triNormal(vWorldPos, nBase, w);
        lin = srgbToLinear(uFoilColor);
        metallic = uFoilMetal;
        rough = triRough(vWorldPos, w);
        if (dot(ns, v) < 0.0) ns = normalize(ns - 1.01 * dot(ns, v) * v);
    } else {
        ns = nBase;
    }
    float vis = sunShadow(vWorldPos, n, uLightDir);
    vec3 dry = shadePbr(lin, rough, metallic, ns, v, vis);
    if (hasFill()) dry += fillPbr(lin, rough, metallic, ns, v);

    // 接触线：厚度过了门槛才算盖上一层汤；门槛带一点噪声，边缘不是完美的等高线
    float grain = 0.5 * noise(vWorldPos.xz * 90.0) + 0.5 * noise(vWorldPos.xz * 260.0);
    float edge = uEdgeMm * (0.6 + 0.8 * grain);
    float cover = top ? smoothstep(0.5 * edge, 1.5 * edge, hb.x) : 0.0;
    if (cover <= 0.0) { fragColor = vec4(applyFog(dry, vWorldPos), 1.0); return; }

    // 液面法线：η = b + h 的梯度（mm / m → 无量纲斜率），中心差分
    vec3 nf = nBase;
    {
        vec2 texel = 1.0 / vec2(uFlowOn > 0.5 ? textureSize(uFlow, 0) : textureSize(uStain, 0));
        float cell = 2.0 * uHalfWidth * texel.x;
        vec2 px = filmAt(uv + vec2(texel.x, 0)), mx = filmAt(uv - vec2(texel.x, 0));
        vec2 pz = filmAt(uv + vec2(0, texel.y)), mz = filmAt(uv - vec2(0, texel.y));
        float gx = ((px.x + px.y) - (mx.x + mx.y)) * 1e-3 / (2.0 * cell);
        float gz = ((pz.x + pz.y) - (mz.x + mz.y)) * 1e-3 / (2.0 * cell);
        nf = normalize(vec3(-gx, 1.0, -gz));
    }
    // 薄膜贴着铝箔的褶皱：只剩零点一毫米的地方，液面跟着褶皱起伏（又湿又亮的碎闪点）；积水厚了液面才是平的
    if (uFoil > 0.5) {
        vec3 nCurve = normalize(nf + (ns - nBase));  // 液面的大起伏 + 铝箔的褶皱
        nf = normalize(mix(nCurve, nf, smoothstep(0.08e-3, 0.6e-3, hb.x * 1e-3)));
    }
    if (dot(nf, v) < 0.0) nf = normalize(nf - 1.01 * dot(nf, v) * v);

    float h = hb.x * 1e-3;  // m
    float nv = max(dot(nf, v), 1e-4);
    float cosT = sqrt(max(1.0 - (1.0 - nv * nv) / (1.33 * 1.33), 0.05));  // 折射后在液体里的角度（Snell，n = 1.33）
    vec3 soup = srgbToLinear(uSoupColor);
    vec3 sigma = liquidAbsorption(soup, uClarity);
    vec3 T = exp(-sigma * h * (1.0 + 1.0 / cosT));
    // 液体自己被照亮的那部分（同 SSFR）：环境光 + 主灯（有影子）+ 补光，按汤色散射
    vec3 illum = uIblOn > 0.5 ? iblDesaturate(texture(uIrradianceMap, nf).rgb) * uIblDiffuse : hemisphere(nf);
    illum += (uSunColor * max(dot(nf, uLightDir), 0.0) * vis + uFillColor * max(dot(nf, uFillDir), 0.0)) / PI;
    // 只剩一层薄膜的地方：汤里的油和汤料留在表面，按 residue 给一点汤色（不然 0.1 mm 的膜几乎完全透明，看不出湿痕）
    float thin = 1.0 - smoothstep(0.05e-3, 0.4e-3, h);
    // 液膜下的铝箔：汤填进褶皱的低处，厚的地方看到的铝箔更平（法线往液面法线靠）
    vec3 under = dry;
    float k = uFlatten * smoothstep(0.05e-3, 0.8e-3, h);
    if (uFoil > 0.5 && k > 0.0) {
        vec3 nU = normalize(mix(ns, nBase, k));
        under = shadePbr(lin, rough, metallic, nU, v, vis);
        if (hasFill()) under += fillPbr(lin, rough, metallic, nU, v);
    }
    under *= mix(vec3(1.0), soup * 1.4, uResidue * thin);
    vec3 body = under * T + soup * illum * (1.0 - T) * uScatter;
    float rf = clamp(uFilmRough, 0.045, 1.0);
    float F = 0.02 + 0.98 * pow(1.0 - nv, 5.0);
    vec3 refl = ambientPbr(vec3(0.0), rf, 0.0, nf, v, vec3(0.02), nv);
    refl += liquidSpec(nf, v, uLightDir, uSunColor, rf) * vis;
    if (hasFill()) refl += liquidSpec(nf, v, uFillDir, uFillColor, rf);
    vec3 wetColor = (1.0 - F) * body + refl;
    fragColor = vec4(applyFog(mix(dry, wetColor, cover), vWorldPos), 1.0);
}

void main() {
    vec3 n = normalize(vNormal);
    if (uShade > 0.5) { shadeFilm(n); return; }
    float wet = 0.0;
    if (n.y > 0.5) {  // 只有朝上的面（箱底顶面）会湿
        vec2 uv = vWorldPos.xz / (2.0 * uHalfWidth) + 0.5;
        float film = uFlowOn > 0.5 ? texture(uFlow, uv).r : texture(uStain, uv).r;
        float grain = 0.5 * noise(vWorldPos.xz * 90.0) + 0.5 * noise(vWorldPos.xz * 260.0);
        wet = 1.0 - exp(-film * (0.55 + 0.9 * grain) / max(uSaturate, 1e-3));
    }

    // 颜色的混合在 sRGB 里做（和 T008 调参时看到的一样），混完再解码
    vec3 albedo = mix(uColor, uColor * uDarken, wet);
    albedo = mix(albedo, albedo * uSoupColor * 1.6, uTint * wet);
    float rough = mix(uRoughness, uWetRough, wet);

    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 lin = srgbToLinear(albedo);
    float metallic = uMetallic;
    vec3 ns = n;  // 着色用的法线
    if (uFoil > 0.5) {
        // 干：铝箔（金属，F0 = 铝的颜色，粗糙度和法线来自贴图）；湿：汤膜（非金属，汤色变暗，粗糙度 stain.wet_rough）
        vec3 w = triWeights(n);
        vec3 nFoil = triNormal(vWorldPos, n, w);
        float c = clamp(wet * uWetCover, 0.0, 1.0);
        vec3 film = srgbToLinear(uSoupColor) * uDarken;  // 汤膜的颜色：汤色，按 stain.darken 压暗（膜下是暗的金属，不是白瓷）
        lin = mix(srgbToLinear(uFoilColor), film, c);
        metallic = (1.0 - c) * uFoilMetal;
        rough = mix(triRough(vWorldPos, w), uWetRough, wet);
        ns = normalize(mix(nFoil, n, wet));  // 汤膜填平了褶皱
        if (dot(ns, v) < 0.0) ns = normalize(ns - 1.01 * dot(ns, v) * v);
    }
    // T021：碗、纸盒、薯条、箱壁投在箱底的影子（主灯）；补光灯不投影子，把影子里提亮一点
    vec3 color = shadePbr(lin, rough, metallic, ns, v, sunShadow(vWorldPos, n, uLightDir));
    if (hasFill()) color += fillPbr(lin, rough, metallic, ns, v);
    fragColor = vec4(applyFog(color, vWorldPos), 1.0);
}
