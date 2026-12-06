// T019：基于物理的着色（Cook-Torrance 微表面模型，金属度-粗糙度工作流）+ 环境光 + 雾。
// T020：环境光换成 IBL（辐照度图 + 预滤波环境图 + BRDF LUT，src/gfx/ibl.h）；uIblOn = 0 时用回 T019 的半球光。
// 所有颜色、亮度都是**线性**的；输出是 HDR 亮度（可以 > 1），由 shaders/post/tonemap.frag 压回屏幕范围。
// 原理、公式推导、每个符号的含义见 docs/algorithms/pbr-tonemap.md。
//
// 用法：#include "common/pbr.glsl"（放在 #version 之后），然后
//   vec3 c = shadePbr(albedo, roughness, metallic, N, V, sunVis);   // 太阳 + 环境光
//   补光灯（T021，只有保温箱）：if (hasFill()) c += fillPbr(albedo, roughness, metallic, N, V);
//   sunVis：太阳可见度 0..1（T021：common/shadow.glsl 的 sunShadow()；不做阴影时传 1.0）
//   c = applyFog(c, worldPos);
// 下面这些 uniform 由 C++ 统一设置（RideFlatScene::applyFrameUniforms、BoxScene::renderTo），已经是线性值。

uniform vec3 uLightDir;       // 指向太阳的单位向量（世界坐标）
uniform vec3 uSunColor;       // 太阳在垂直入射时给的辐照度 E（颜色 × 强度，线性）
uniform vec3 uAmbientSky;     // 天空半球的辐亮度（朝上的面看到的环境光，线性）
uniform vec3 uAmbientGround;  // 地面半球的辐亮度（朝下的面看到的环境光，线性）
uniform vec3 uCamPos;
uniform vec3 uFogColor;       // 雾色（线性）
uniform float uFogDensity;    // 指数雾浓度 1/m
uniform float uRoughness;     // 粗糙度 0（镜面）..1（完全哑光），这一次 draw call 的材质
uniform float uMetallic;      // 金属度 0（塑料、漆、石头）..1（金属）
uniform vec3 uFillDir;       // T021：补光灯（只有保温箱用）指向灯的单位向量。补光不投影子，只把主灯的影子照亮一些
uniform vec3 uFillColor;     // 它的辐照度 E（线性）。城市里不设，恒为 0 → hasFill() 为假，什么都不算

// T020 IBL（src/gfx/ibl.h；C++ 的 setIblUniforms / bindIblTextures 设置）
layout(binding = 6) uniform samplerCube uIrradianceMap;  // 辐照度图：E(n)/π
layout(binding = 7) uniform samplerCube uPrefilterMap;   // 预滤波环境图：mip = 粗糙度 × uIblMaxMip
layout(binding = 8) uniform sampler2D uBrdfLut;          // (N·V, 粗糙度) → (A, B)
uniform float uIblOn;          // 1 = 用 IBL；0 = 用回 T019 的半球光（对比、排错用）
uniform float uIblDiffuse;     // 漫反射环境光倍数（城市 = light.ambient_intensity × ibl.diffuse）
uniform float uIblSpecular;    // 镜面环境光倍数
uniform float uIblSaturation;  // 环境光的饱和度（1 原样、0 灰）：天空很蓝，城市不要那么蓝（D082）
uniform float uIblMaxMip;      // 预滤波图最后一级 mip 的编号

const float PI = 3.14159265358979;

// ---- Cook-Torrance 的三个因子 ----
// 微表面理论：宏观上平的表面，微观上是无数朝向各异的小镜面。只有法线恰好等于半程向量 H = normalize(L + V)
// 的那些小镜面，才会把光从 L 反射到 V。

// D：法线分布（GGX / Trowbridge-Reitz）—— 朝向 H 的小镜面占多少。α = 粗糙度²（Disney 的重新映射，拖动手感更均匀）。
// α 小：小镜面几乎都朝 N，D 是一个又高又窄的尖峰（小而亮的高光）；α 大：朝向很散，D 又矮又宽（大而暗的高光）。
float distributionGGX(float NdotH, float a) {
    float a2 = a * a;
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}

// G：几何遮蔽（Smith + Schlick-GGX）—— 斜着看或斜着照时，小镜面互相挡住，有一部分光进不来、出不去。
// 直射光的 k = (粗糙度 + 1)² / 8（UE4 的取法）。G = G1(视线) × G1(光线)。
float geometrySchlickGGX(float NdotX, float k) { return NdotX / (NdotX * (1.0 - k) + k); }
float geometrySmith(float NdotV, float NdotL, float roughness) {
    float r = roughness + 1.0;
    float k = r * r / 8.0;
    return geometrySchlickGGX(NdotV, k) * geometrySchlickGGX(NdotL, k);
}

// F：菲涅耳（Schlick 近似）—— 反射率随角度变化：正对着看只反射 F0，掠射时趋近 100%。
// F0：非金属约 0.04（4%，水 0.02），金属等于它自己的颜色（金属的颜色全来自反射）。
vec3 fresnelSchlick(float cosTheta, vec3 F0) { return F0 + (1.0 - F0) * pow(1.0 - cosTheta, 5.0); }

// ---- 环境光（T020 换成 IBL 之前的过渡，D077）----
// 半球光：天空是一个亮度 uAmbientSky 的半球，地面是一个亮度 uAmbientGround 的半球。
// 朝向 n 看到的环境亮度 ≈ 按 n 朝上的程度在两者之间插值（和以前的 Lambert 版一样）。
vec3 hemisphere(vec3 n) { return mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5); }

// 环境镜面反射的 BRDF 积分：Karis 2014（UE4 移动端）对「split-sum」查找表的解析拟合，返回 (A, B)，
// 环境反射率 = F0·A + B。T020 起只在 uIblOn = 0 时用；IBL 开着时查真正预计算的 BRDF LUT。
vec2 envBrdfApprox(float roughness, float NdotV) {
    const vec4 c0 = vec4(-1.0, -0.0275, -0.572, 0.022);
    const vec4 c1 = vec4(1.0, 0.0425, 1.04, -0.04);
    vec4 r = roughness * c0 + c1;
    float a004 = min(r.x * r.x, exp2(-9.28 * NdotV)) * r.x + r.y;
    return vec2(-1.04, 1.04) * a004 + r.zw;
}

// 一盏直射光的贡献（Cook-Torrance）：Lo = (kd·albedo/π + D·G·F / (4·N·L·N·V)) · E · N·L。
// L：指向灯的单位向量，E：灯垂直入射时给的辐照度。roughness 要先 clamp 过。
vec3 directPbr(vec3 albedo, float roughness, float metallic, vec3 N, vec3 V, vec3 L, vec3 E) {
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    float NdotV = max(dot(N, V), 1e-4);
    vec3 H = normalize(V + L);
    float NdotL = max(dot(N, L), 0.0);
    float NdotH = max(dot(N, H), 0.0);
    float a = roughness * roughness;
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
    vec3 spec = distributionGGX(NdotH, a) * geometrySmith(NdotV, NdotL, roughness) * F / (4.0 * NdotV * NdotL + 1e-4);
    // 被镜面反射掉的那部分（F）不再进入材质做漫反射；金属没有漫反射（光进去就被吸收了）
    vec3 kd = (1.0 - F) * (1.0 - metallic);
    return (kd * albedo / PI + spec) * E * NdotL;
}

// 降低饱和度：按亮度（Rec.709 权重）混向灰色，亮度不变
vec3 iblDesaturate(vec3 c) {
    float y = dot(c, vec3(0.2126, 0.7152, 0.0722));
    return mix(vec3(y), c, uIblSaturation);
}

// 环境光 = 漫反射 + 镜面（split-sum）。roughness 已 clamp。
//   漫反射：Lambert 对整个半球积分 = albedo/π · E(N) = albedo · 辐照度图(N)
//   镜面：  ∫ L·BRDF·cos dω ≈ 预滤波图(R, 粗糙度) × (F0·A + B)，(A, B) 查 BRDF LUT
//   kd = (1 − 镜面反射率)(1 − 金属度)：被镜面反射掉的那部分不再进入材质做漫反射（能量守恒）
vec3 ambientPbr(vec3 albedo, float roughness, float metallic, vec3 N, vec3 V, vec3 F0, float NdotV) {
    vec3 R = reflect(-V, N);
    if (uIblOn > 0.5) {
        vec2 ab = texture(uBrdfLut, vec2(NdotV, roughness)).rg;
        vec3 specEnv = F0 * ab.x + ab.y;
        vec3 kdEnv = (1.0 - specEnv) * (1.0 - metallic);
        vec3 irradiance = iblDesaturate(texture(uIrradianceMap, N).rgb) * uIblDiffuse;
        vec3 prefiltered = iblDesaturate(textureLod(uPrefilterMap, R, roughness * uIblMaxMip).rgb) * uIblSpecular;
        return kdEnv * albedo * irradiance + specEnv * prefiltered;
    }
    // T019 的半球光（IBL 之前的过渡，D077）
    float a = roughness * roughness;
    vec2 ab = envBrdfApprox(roughness, NdotV);
    vec3 specEnv = F0 * ab.x + ab.y;
    vec3 kdEnv = (1.0 - specEnv) * (1.0 - metallic);
    vec3 diffuseEnv = kdEnv * albedo * hemisphere(N);
    // 镜面：沿反射方向看环境。越粗糙，反射的方向越分散，平均起来越接近「朝法线方向看到的」环境
    vec3 Rb = normalize(mix(R, N, a));
    return diffuseEnv + specEnv * hemisphere(Rb);
}

// 完整的着色：太阳（直射光，Cook-Torrance）+ 环境光（漫反射 + 镜面）。N、V 已归一化。
// sunVis（T021）：太阳有多少没被挡住。影子只挡**直射**这一项：站在影子里仍看得见天空，环境光照常
vec3 shadePbr(vec3 albedo, float roughness, float metallic, vec3 N, vec3 V, float sunVis) {
    roughness = clamp(roughness, 0.045, 1.0);  // 太小时 GGX 的尖峰比一个像素还细，会闪
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    float NdotV = max(dot(N, V), 1e-4);

    // ① 太阳；② 环境光（T020：IBL）
    vec3 direct = directPbr(albedo, roughness, metallic, N, V, uLightDir, uSunColor) * sunVis;

    return direct + ambientPbr(albedo, roughness, metallic, N, V, F0, NdotV);
}

// 补光灯（T021，保温箱）：摄影里的「主光 + 补光」。主光（uLightDir）投影子；补光从另一侧打一盏较弱的灯，
// **不投影子**，作用是把主光照不到的那一侧和影子里提亮一点，影子还是只有一层（主光的）。
// 只有直射项；环境光已经在 shadePbr 里算过一次，不再重复。
bool hasFill() { return dot(uFillColor, vec3(1.0)) > 0.0; }
vec3 fillPbr(vec3 albedo, float roughness, float metallic, vec3 N, vec3 V) {
    return directPbr(albedo, clamp(roughness, 0.045, 1.0), metallic, N, V, uFillDir, uFillColor);
}

// 指数雾：离相机越远越接近雾色（在线性空间里混合）
vec3 applyFog(vec3 color, vec3 worldPos) {
    float dist = length(worldPos - uCamPos);
    float fog = 1.0 - exp(-uFogDensity * dist);
    return mix(color, uFogColor, fog);
}
