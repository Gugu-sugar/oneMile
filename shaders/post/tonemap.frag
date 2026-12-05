#version 450 core
// T019 色调映射：HDR 画布（RGBA16F，亮度可以 > 1）→ 屏幕（0..1，sRGB 编码）。
// 顶点着色器借用 sky.vert 的全屏三角形；视口设成要贴到的那一格，画布和格子一样大，所以是 1:1。
//
// 三步：
//   ① 曝光：整体乘一个系数，相当于相机的光圈 / 快门，决定「多亮算中灰」
//   ② 色调曲线：把 [0, ∞) 压到 [0, 1]（ACES / Reinhard / 不映射，F1 的 post.tonemap 切换）
//   ③ sRGB 编码：线性 → 显示器的非线性编码
#include "common/color.glsl"

in vec2 vUv;
out vec4 fragColor;

layout(binding = 0) uniform sampler2D uHdr;
uniform float uExposure;
uniform float uMode;  // 0 不映射（截断到 1）、1 Reinhard、2 ACES（Shader::set 只有 float 版，按最近的整数取）

void main() {
    vec3 c = texture(uHdr, vUv).rgb * uExposure;
    int mode = int(uMode + 0.5);
    vec3 m = mode == 1 ? tonemapReinhard(c) : mode == 2 ? tonemapAces(c) : clamp(c, 0.0, 1.0);
    fragColor = vec4(linearToSrgb(m), 1.0);
}
