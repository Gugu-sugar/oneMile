#version 450 core
// 汤面（T006）：高度场网格。顶点位置已经在箱子坐标系里（CPU 每帧算好），所以没有模型矩阵。
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;  // 由相邻格子的汤面高度差算出
layout(location = 2) in float aDepth;  // 这一点的水深 m；没有汤的地方 ≤ 0

uniform mat4 uViewProj;  // 箱子坐标系 → 裁剪空间（proj · view）

out vec3 vWorldPos;
out vec3 vNormal;
out float vDepth;

void main() {
    vWorldPos = aPos;
    vNormal = aNormal;
    vDepth = aDepth;  // 光栅化时在三角形内线性插值：恰好在汤面碰到碗壁的地方过零
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
