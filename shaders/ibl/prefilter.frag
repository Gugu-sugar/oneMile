#version 450 core
// T020：预滤波环境图（镜面反射用，split-sum 的第一项，Karis 2013）。
// 镜面反射要算 ∫ L(ω)·BRDF·cos dω，BRDF 的形状随粗糙度变：光滑 → 只看反射方向那一点；粗糙 → 看一大片。
// split-sum 把它拆成两项相乘：① 环境光按 GGX 波瓣模糊后的结果（这张图）② BRDF 自己的积分（BRDF LUT）。
// ① 和视线有关，为了能预先算好，假设 N = V = R（正对着看），于是每个反射方向 R 只要算一次：
//   prefiltered(R) ≈ Σ L(l_k)·(N·l_k) / Σ (N·l_k)，l_k 是按 GGX 重要性采样出的光线方向
// 粗糙度越大越模糊，分辨率可以越低 → 每一级 mip 对应一个粗糙度（mip 0 = 0，最后一级 = 1）。
#include "common/ibl.glsl"

in vec2 vUv;
out vec4 fragColor;

layout(binding = 0) uniform samplerCube uEnv;
uniform float uFace;          // 0..5，画的是哪个面（Shader::set 只有 float 版，按最近的整数取）
uniform float uRoughness;   // 这一级 mip 对应的粗糙度
uniform float uSourceSize;  // 源图 mip 0 的边长（按 PDF 选源 mip 用）
uniform float uSamples;       // 样本数（float uniform，按整数用）

void main() {
    vec3 N = normalize(cubeDir(int(uFace + 0.5), vUv));
    // 粗糙度 0：就是镜面，直接取源图（GGX 在 α = 0 时是一个 δ 函数，重要性采样会除以 0）
    if (uRoughness < 1e-3) {
        fragColor = vec4(textureLod(uEnv, N, 0.0).rgb, 1.0);
        return;
    }
    vec3 R = N, V = R;
    vec3 sum = vec3(0.0);
    float weight = 0.0;
    // 一个源纹素张开的立体角（整张 cubemap 是 4π，6 个面）
    float saTexel = 4.0 * PI_IBL / (6.0 * uSourceSize * uSourceSize);
    int n = int(uSamples + 0.5);
    for (int i = 0; i < n; ++i) {
        vec3 H = importanceSampleGgx(hammersley(uint(i), uint(n)), N, uRoughness);
        vec3 L = normalize(2.0 * dot(V, H) * H - V);  // 视线按 H 反射 = 光线方向
        float NdotL = dot(N, L);
        if (NdotL > 0.0) {
            // 按这个样本「代表」的立体角选源图的 mip（Colbert & Křivánek 2007）：
            // 样本稀的方向代表一大片，就从模糊的 mip 取，否则一个很亮的小点会变成噪点
            float NdotH = max(dot(N, H), 0.0), HdotV = max(dot(H, V), 0.0);
            float pdf = ggxD(NdotH, uRoughness) * NdotH / (4.0 * HdotV) + 1e-4;
            float saSample = 1.0 / (float(n) * pdf + 1e-4);
            float lod = 0.5 * log2(saSample / saTexel) + 1.0;
            sum += textureLod(uEnv, L, max(lod, 0.0)).rgb * NdotL;
            weight += NdotL;
        }
    }
    fragColor = vec4(sum / max(weight, 1e-4), 1.0);
}
