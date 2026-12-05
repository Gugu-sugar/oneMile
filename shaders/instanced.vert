#version 450 core
// 实例化版本的 lambert.vert（T010）：模型矩阵和颜色不再是 uniform，而是每个实例一份的顶点属性。
// 同一个立方体网格画 N 遍，第 k 遍时 aModel / aColor 取实例缓冲里的第 k 项（divisor = 1）。
#include "common/color.glsl"

layout(location = 0) in vec3 aPos;     // 模型空间顶点（每顶点）
layout(location = 1) in vec3 aNormal;  // 模型空间法线（每顶点）
layout(location = 2) in mat4 aModel;   // 模型 → 世界（每实例；mat4 占 location 2、3、4、5 四个槽）
layout(location = 6) in vec3 aColor;   // 反照率（每实例，sRGB）

uniform mat4 uViewProj;  // 世界 → 裁剪空间（proj · view）

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;  // 线性

void main() {
    vec4 world = aModel * vec4(aPos, 1.0);
    vWorldPos = world.xyz;
    // 和 lambert.vert 一样：法线乘模型矩阵左上 3×3 的逆转置，非均匀缩放（扁盒子、高楼）时法线才不会歪
    vNormal = mat3(transpose(inverse(aModel))) * aNormal;
    // T019（D077）：实例颜色是 sRGB，在顶点着色器里解码成线性（一个实例的顶点颜色都一样，比在片元里解码省）
    vColor = srgbToLinear(aColor);
    gl_Position = uViewProj * world;
}
