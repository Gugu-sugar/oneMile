#version 450 core
// 箱内固体的材质着色器（T023）：和 lambert.vert 一样做 MVP 变换，另外把物体坐标传下去，
// 薯条的花纹在它自己的物体坐标里贴，所以薯条怎么转，花纹就跟着怎么转（A3）。
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat4 uViewProj;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vObjPos;
out vec3 vObjNormal;

void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorldPos = world.xyz;
    vNormal = mat3(transpose(inverse(uModel))) * aNormal;  // 法线乘模型矩阵的逆转置
    vObjPos = aPos;
    vObjNormal = aNormal;
    gl_Position = uViewProj * world;
}
