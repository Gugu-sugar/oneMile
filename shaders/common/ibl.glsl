// T020：IBL 预计算共用的函数（只给 shaders/ibl/*.frag 用；着色时采样 IBL 的代码在 common/pbr.glsl）。
// 和 src/gfx/ibl.cpp 里的 CPU 版本是同一套公式（那边有单元测试），改一边要同步另一边。
// 原理见 docs/algorithms/ibl-skybox.md。

const float PI_IBL = 3.14159265358979;

// cubemap 第 face 个面上的纹理坐标 uv ∈ [0,1]² → 世界方向（未归一化）。
// 面的顺序和 GL 一致：0 +X、1 −X、2 +Y、3 −Y、4 +Z、5 −Z。
// s、t = 2·uv − 1；GL 规范里每个面的 (s, t) 和方向的对应关系（采样时硬件按同一张表反查）：
//   +X: ( 1, −t, −s)   −X: (−1, −t,  s)
//   +Y: ( s,  1,  t)   −Y: ( s, −1, −t)
//   +Z: ( s, −t,  1)   −Z: (−s, −t, −1)
// 画进某个面时，片元的 gl_FragCoord.y 从 0 往上数正好是纹理的第 0 行往后数，所以 uv 直接用全屏三角形的 vUv。
vec3 cubeDir(int face, vec2 uv) {
    float s = uv.x * 2.0 - 1.0, t = uv.y * 2.0 - 1.0;
    if (face == 0) return vec3(1.0, -t, -s);
    if (face == 1) return vec3(-1.0, -t, s);
    if (face == 2) return vec3(s, 1.0, t);
    if (face == 3) return vec3(s, -1.0, -t);
    if (face == 4) return vec3(s, -t, 1.0);
    return vec3(-s, -t, -1.0);
}

// Hammersley 低差异序列：第 i 个点 = (i/N, i 的二进制位倒过来当小数)。
// 和纯随机数比，点在 [0,1]² 里分布得均匀得多，同样的样本数积分误差小得多（准蒙特卡洛）。
float radicalInverse(uint bits) {
    bits = (bits << 16u) | (bits >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    return float(bits) * 2.3283064365386963e-10;  // / 2³²
}
vec2 hammersley(uint i, uint n) { return vec2(float(i) / float(n), radicalInverse(i)); }

// GGX 重要性采样：按 D(h)·(n·h) 的分布抽一个半程向量 h（切线空间里先算，再转到以 N 为 z 轴的世界坐标）。
// 粗糙度小时 h 几乎都贴着 N（只需要很少的样本就能把尖锐的反射积分准），粗糙度大时 h 散得很开。
//   cosθ = √((1 − ξ₂) / (1 + (α² − 1)·ξ₂))，φ = 2π·ξ₁，α = 粗糙度²
vec3 importanceSampleGgx(vec2 xi, vec3 N, float roughness) {
    float a = roughness * roughness;
    float phi = 2.0 * PI_IBL * xi.x;
    float cosTheta = sqrt((1.0 - xi.y) / (1.0 + (a * a - 1.0) * xi.y));
    float sinTheta = sqrt(1.0 - cosTheta * cosTheta);
    vec3 h = vec3(cos(phi) * sinTheta, sin(phi) * sinTheta, cosTheta);
    vec3 up = abs(N.z) < 0.999 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
    vec3 tx = normalize(cross(up, N));
    vec3 ty = cross(N, tx);
    return normalize(tx * h.x + ty * h.y + N * h.z);
}

// GGX 法线分布 D（和 pbr.glsl 的 distributionGGX 一样；这里单独写一份，因为预计算着色器不 include pbr.glsl）
float ggxD(float NdotH, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / (PI_IBL * d * d);
}
