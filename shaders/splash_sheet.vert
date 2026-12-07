#version 450 core
// 液膜（T022，D086）：碗沿翻出去的一整张汤膜。顶点就是膜上的抛体点（CPU 每帧插值好），法线由周围三角形算好。
layout(location = 0) in vec3 aPos;     // 箱子坐标系
layout(location = 1) in vec3 aNormal;

uniform mat4 uViewProj;

out vec3 vWorldPos;
out vec3 vNormal;

void main() {
    vWorldPos = aPos;
    vNormal = aNormal;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
