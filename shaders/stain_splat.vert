#version 450 core
// 湿痕斑点：把一块高斯斑点的包围矩形画进累积纹理。
// 没有顶点数据，四个角由 gl_VertexID 算出来。纹理的 (0,1)² 对应箱底的 [-半宽, 半宽]²。
uniform vec2 uCenter;     // 斑点中心（箱子坐标系 x、z，米）
uniform vec2 uDir;        // 拉长方向（单位向量）
uniform vec2 uSigma;      // (σ_沿, σ_横)，米
uniform float uHalfWidth;  // 箱底半宽，米

out vec2 vLocal;  // 以 σ 为单位的局部坐标：高斯函数在这个坐标里是圆的

const float kExtent = 3.5;  // 矩形画到 3.5σ

void main() {
    vec2 corner = vec2((gl_VertexID & 1) != 0 ? 1.0 : -1.0, (gl_VertexID & 2) != 0 ? 1.0 : -1.0) * kExtent;
    vLocal = corner;
    vec2 across = vec2(-uDir.y, uDir.x);
    vec2 world = uCenter + uDir * corner.x * uSigma.x + across * corner.y * uSigma.y;
    gl_Position = vec4(world / uHalfWidth, 0.0, 1.0);  // 米 → NDC：箱底正好铺满整张纹理
}
