#version 450 core
// 课上的 MVP 变换就写在这里：模型矩阵把方块放到世界里，viewProj = 投影 × 观察。
layout(location = 0) in vec3 aPos;     // 模型空间的顶点位置（来自 Mesh 的 VBO）
layout(location = 1) in vec3 aNormal;  // 模型空间的法线

uniform mat4 uModel;     // 模型 → 世界
uniform mat4 uViewProj;  // 世界 → 裁剪空间（proj · view）

out vec3 vWorldPos;
out vec3 vNormal;

void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorldPos = world.xyz;
    // 法线不能直接乘模型矩阵：方块被拉长（非均匀缩放）时法线会歪。
    // 正确做法是乘「模型矩阵左上 3x3 的逆转置」，课上推导过的法线变换。
    vNormal = mat3(transpose(inverse(uModel))) * aNormal;
    gl_Position = uViewProj * world;
}
