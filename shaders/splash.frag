#version 450 core
// 飞溅液团、液滴（T022，D085）：先在方片上抠出轮廓，里面的点当成鼓起来的曲面算法线，再和别的物体一样走 PBR。
//
// 课上画球要很多三角形；这里每颗只有 2 个三角形，形状是片元着色器算出来的（impostor）：
//   1. 方片上的点除以两个半轴，变成单位坐标 p（椭圆 → 单位圆）。
//   2. 液团的轮廓不是圆：极坐标下半径 R(θ) = 1 + w·Σ c_l·cos(l·θ + φ_l)·(0.55 + 0.45·cos(ω_l·t + ψ_l))，
//      l = 2、3、4 是液滴振动的前三个模态（l = 2 是压扁、拉长，3 是三角形，4 是四瓣），
//      ω_l = √(l(l−1)(l+2)·σ/(ρr³)) 是 Rayleigh（1879）算出的自由振动频率：越小的团晃得越快。
//      φ、ψ 由每团的种子决定，所以每团形状不同。溅起的小液滴 w = 0，就是圆。
//   3. q = p / R(θ)：|q| > 1 在轮廓外，丢掉（discard）。轮廓里面当成球面：
//      n = q.x·A + q.y·B + √(1 − |q|²)·(指向相机)，A、B 是方片的两根轴。
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"

in vec2 vLocal;
in vec2 vSemi;
in vec3 vShape;
in vec3 vCenter;
in vec3 vAxisA;
in vec3 vAxisB;
in vec3 vToCam;
in float vRadius;
out vec4 fragColor;

uniform vec3 uColor;      // 汤的颜色（sRGB，和汤面同一个 soup.color）
uniform float uWobble;    // 轮廓起伏的幅度（相对半径）
uniform float uSigmaRho;  // 表面张力 / 密度 m³/s²

void main() {
    if (uShadowPass > 0.5) return;
    vec2 p = vLocal / vSemi;
    float R = 1.0;
    if (vShape.z > 0.5 && uWobble > 0.0) {
        float th = atan(p.y, p.x);
        float seed = vShape.x, age = vShape.y;
        float r3 = vRadius * vRadius * vRadius;
        const float c[3] = float[3](1.0, 0.6, 0.35);
        float bump = 0.0;
        for (int k = 0; k < 3; ++k) {
            float l = float(k + 2);
            float omega = sqrt(l * (l - 1.0) * (l + 2.0) * uSigmaRho / r3);  // rad/s
            float phi = 6.2831853 * fract(seed * (7.13 + 3.71 * l));          // 轮廓的朝向
            float psi = 6.2831853 * fract(seed * (17.9 + 5.3 * l));           // 振动的初相
            bump += c[k] * cos(l * th + phi) * (0.55 + 0.45 * cos(omega * age + psi));
        }
        R = 1.0 + uWobble * bump;
    }
    vec2 q = p / R;
    float d2 = dot(q, q);
    if (d2 > 1.0) discard;
    float h = sqrt(1.0 - d2);
    vec3 n = normalize(q.x * vAxisA + q.y * vAxisB + h * vToCam);
    vec3 worldPos = vCenter + vAxisA * vLocal.x + vAxisB * vLocal.y + vToCam * (h * vSemi.y);  // 曲面上的点
    vec3 v = normalize(uCamPos - worldPos);
    vec3 albedo = srgbToLinear(uColor);
    vec3 color = shadePbr(albedo, uRoughness, 0.0, n, v, sunShadow(worldPos, n, uLightDir));
    if (hasFill()) color += fillPbr(albedo, uRoughness, 0.0, n, v);
    fragColor = vec4(color, 1.0);
}
