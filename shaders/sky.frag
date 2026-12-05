#version 450 core
// 天空渐变：每个像素执行一次。根据像素在屏幕上的高度，在地平线色和天顶色之间混合，再加一点暗角。
// 课上的「光照公式」也写在片元着色器里，只是输入从「屏幕高度」变成了法线、光源方向等。
// T019：输出线性 HDR 亮度（画进 HDR 画布，最后统一做色调映射），所以先把 sRGB 颜色解码。
// 渐变本身仍在 sRGB 里插值（和以前看起来一样），插值完再解码。
#include "common/color.glsl"

in vec2 vUv;
out vec4 fragColor;

uniform vec3 uHorizon;     // 地平线颜色（tuning: sky.horizon，sRGB）
uniform vec3 uZenith;      // 天顶颜色（tuning: sky.zenith，sRGB）
uniform float uVignette;   // 暗角强度 0..1（tuning: sky.vignette）
uniform float uIntensity;  // 天空亮度倍数（T019，tuning: sky.intensity；没设过时是 0，按 1 处理）

void main() {
    // smoothstep 让过渡在中间更柔和，两端更平
    float t = smoothstep(0.0, 1.0, vUv.y);
    vec3 color = mix(uHorizon, uZenith, t);

    // 暗角：离屏幕中心越远越暗
    vec2 d = vUv - 0.5;
    color *= 1.0 - uVignette * dot(d, d) * 2.0;

    fragColor = vec4(srgbToLinear(color) * (uIntensity > 0.0 ? uIntensity : 1.0), 1.0);
}
