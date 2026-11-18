#version 450 core
// 高斯斑点的厚度：w = 峰值 · exp(−(a² + b²)/2)，a、b 是以 σ 为单位的距离。
// 输出经加法混合累加到 R16F 纹理里（单位 mm）。
in vec2 vLocal;
out vec4 fragColor;

uniform float uAmp;  // 峰值厚度 mm

void main() {
    fragColor = vec4(uAmp * exp(-0.5 * dot(vLocal, vLocal)), 0.0, 0.0, 1.0);
}
