#version 450 core
// T020：BRDF 查找表（split-sum 的第二项）。横轴 N·V（0..1），纵轴粗糙度（0..1），存 (A, B)：
//   ∫ BRDF·cos dω = F0·A + B
// 来历：把 Schlick 菲涅耳 F = F0 + (1−F0)(1−v·h)⁵ 代进镜面 BRDF 的积分，F0 能提到积分外面，
// 剩下两个只和 (N·V, 粗糙度) 有关的积分 A、B，和环境、和材质颜色都无关 → 整个程序只要算一张表。
// 用 GGX 重要性采样做蒙特卡洛积分，每个样本的权重 = G·(v·h) / ((n·h)·(n·v))（pdf 和 D 约掉了）。
// IBL 的几何项 k = α/2（α = 粗糙度²），和直射光的 (r+1)²/8 不同（Karis 2013：那个是给点光源去「过亮」用的）。
// 和 src/gfx/ibl.cpp 的 integrateBrdf()（CPU 版，有单元测试）同一套公式。
#include "common/ibl.glsl"

in vec2 vUv;
out vec4 fragColor;

uniform float uSamples;       // 样本数（float uniform，按整数用）

float gSchlick(float NdotX, float k) { return NdotX / (NdotX * (1.0 - k) + k); }

void main() {
    // 纹素中心：vUv 本来就是中心（gl_FragCoord + 0.5 那一套由光栅化给出），N·V 不取 0 免得除零
    float NdotV = max(vUv.x, 1e-3);
    float roughness = vUv.y;
    vec3 V = vec3(sqrt(1.0 - NdotV * NdotV), 0.0, NdotV);
    vec3 N = vec3(0.0, 0.0, 1.0);
    float k = roughness * roughness / 2.0;
    float A = 0.0, B = 0.0;
    int n = int(uSamples + 0.5);
    for (int i = 0; i < n; ++i) {
        vec3 H = importanceSampleGgx(hammersley(uint(i), uint(n)), N, max(roughness, 1e-3));
        vec3 L = normalize(2.0 * dot(V, H) * H - V);
        float NdotL = max(L.z, 0.0), NdotH = max(H.z, 0.0), VdotH = max(dot(V, H), 0.0);
        if (NdotL > 0.0) {
            float G = gSchlick(NdotV, k) * gSchlick(NdotL, k);
            float gVis = G * VdotH / (NdotH * NdotV);
            float Fc = pow(1.0 - VdotH, 5.0);
            A += (1.0 - Fc) * gVis;
            B += Fc * gVis;
        }
    }
    fragColor = vec4(A / float(n), B / float(n), 0.0, 1.0);
}
