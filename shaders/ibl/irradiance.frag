#version 450 core
// T020：辐照度图（漫反射用）。对每个法线方向 n，把整个半球的环境光按余弦加权加起来：
//   E(n) = ∫_半球 L(ω) · (n·ω) dω
// Lambert 漫反射出射亮度 = albedo/π · E(n)，所以这里存 E(n)/π（和 T019 半球光 hemisphere(n) 的单位相同，
// 着色时漫反射 = kd · albedo · 采样值）。
// 积分用球坐标均匀步进：dω = sinθ dθ dφ，所以每个样本的权重是 cosθ·sinθ；
//   E/π ≈ π · (Σ L·cosθ·sinθ) / 样本数   （推导见 docs/algorithms/ibl-skybox.md）
// 辐照度变化很慢（是环境图的「极度模糊版」），32² 就够了；源图从低一级的 mip 采样，避免漏掉小亮点。
#include "common/ibl.glsl"

in vec2 vUv;
out vec4 fragColor;

layout(binding = 0) uniform samplerCube uEnv;
uniform float uFace;          // 0..5，画的是哪个面（Shader::set 只有 float 版，按最近的整数取）
uniform float uSourceLod;   // 从源图的第几级 mip 采样
uniform float uStep;        // 步长（弧度）

void main() {
    vec3 N = normalize(cubeDir(int(uFace + 0.5), vUv));
    vec3 up = abs(N.y) < 0.999 ? vec3(0.0, 1.0, 0.0) : vec3(0.0, 0.0, 1.0);
    vec3 right = normalize(cross(up, N));
    up = cross(N, right);

    vec3 sum = vec3(0.0);
    float count = 0.0;
    for (float phi = 0.0; phi < 2.0 * PI_IBL; phi += uStep) {
        for (float theta = 0.0; theta < 0.5 * PI_IBL; theta += uStep) {
            // 切线空间（N 为 z 轴）里的方向 → 世界方向
            vec3 ts = vec3(sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta));
            vec3 w = ts.x * right + ts.y * up + ts.z * N;
            sum += textureLod(uEnv, w, uSourceLod).rgb * cos(theta) * sin(theta);
            count += 1.0;
        }
    }
    fragColor = vec4(PI_IBL * sum / count, 1.0);
}
