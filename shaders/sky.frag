#version 450 core
// 天空渐变：每个像素执行一次。根据像素在屏幕上的高度，在地平线色和天顶色之间混合，再加一点暗角。
// 课上的「光照公式」以后也写在片元着色器里，只是输入从「屏幕高度」变成了法线、光源方向等。

in vec2 vUv;
out vec4 fragColor;

uniform vec3 uHorizon;     // 地平线颜色（tuning: sky.horizon）
uniform vec3 uZenith;      // 天顶颜色（tuning: sky.zenith）
uniform float uVignette;   // 暗角强度 0..1（tuning: sky.vignette）

void main() {
    // smoothstep 让过渡在中间更柔和，两端更平
    float t = smoothstep(0.0, 1.0, vUv.y);
    vec3 color = mix(uHorizon, uZenith, t);

    // 暗角：离屏幕中心越远越暗
    vec2 d = vUv - 0.5;
    color *= 1.0 - uVignette * dot(d, d) * 2.0;

    fragColor = vec4(color, 1.0);
}
