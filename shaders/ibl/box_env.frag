#version 450 core
// T020（D081）：保温箱内部的「环境」→ cubemap 的一个面。
// 箱子是开口朝上的长方体：站在碗心附近往四周看，朝上穿过箱口的方向是亮的（外面的灯和天空），
// 其余方向都撞上箱壁、箱底，是暗的。和汤面倒影（soup.frag 的 boxRadiance）是同一个模型，只是烘进 cubemap，
// 碗、纸盒、薯条、以后的铝箔都能用它做环境光和反射。输出线性亮度。
#include "common/ibl.glsl"

in vec2 vUv;
out vec4 fragColor;

uniform float uFace;          // 0..5，画的是哪个面（Shader::set 只有 float 版，按最近的整数取）
uniform vec3 uOrigin;      // 从哪里往外看（箱子坐标系，取碗心）
uniform float uBoxHalf;    // 箱内半宽 m
uniform float uBoxTop;     // 箱口的高度 m（箱子坐标系）
uniform float uSoft;       // 箱口边缘的模糊宽度 m
uniform float uOpen;       // 箱口外的亮度（线性）
uniform float uWall;       // 箱壁、箱底的亮度（线性）

void main() {
    vec3 d = normalize(cubeDir(int(uFace + 0.5), vUv));
    float L = uWall;
    if (d.y > 1e-4) {
        // 光线 origin + t·d 到达箱口平面 y = uBoxTop 时 t = (uBoxTop − origin.y) / d.y，
        // 落点的 x、z 都在 ±uBoxHalf 以内就是从箱口出去了
        float t = (uBoxTop - uOrigin.y) / d.y;
        vec2 hit = uOrigin.xz + t * d.xz;
        float outside = max(abs(hit.x), abs(hit.y)) - uBoxHalf;
        L = mix(uOpen, uWall, smoothstep(-uSoft, uSoft, outside));
    }
    fragColor = vec4(vec3(L), 1.0);
}
