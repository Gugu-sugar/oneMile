#version 450 core
// 基于 Truong & Yuksel 2018 narrow-range 思路的有界变体：正眼深度、保留空背景，
// 排除独立前景层，远层截到中心附近。不是普通 Gaussian blur，不跨越物体填洞。
layout(binding=0) uniform sampler2D uDepth;
uniform vec2 uSize;
uniform mat4 uProj;
uniform float uRadius;
in vec2 vUV;
layout(location=0) out float result;
void main() {
    float center = texture(uDepth, vUV).r;
    if (center <= 0.0) { result = 0.0; return; }
    int radius = int(clamp(ceil(uRadius * uProj[1][1] * uSize.y * 0.5 / center), 1.0, 6.0));
    float delta = max(uRadius * 1.5, 0.001), mu = 0.5 * delta;
    float sum = 0.0, weights = 0.0;
    for (int y=-radius; y<=radius; ++y) for (int x=-radius; x<=radius; ++x) {
        float z = texture(uDepth, vUV + vec2(x,y)/uSize).r;
        if (z <= 0.0 || z < center-delta) continue;
        float bounded = z <= center+delta ? z : center+mu;
        float weight = exp(-2.0 * float(x*x+y*y) / float(radius*radius));
        sum += weight*bounded; weights += weight;
    }
    result = sum / max(weights, 1e-8);
}
