#version 450 core
// 保温箱箱底：在 Lambert 的基础上，按湿痕纹理改变表面的外观（tech-spec §4.3）。
// 湿的表面看起来更暗：水填平了表面的微小凹凸，进入材质的光更难散射出来；
// 同时更光滑，所以有一块更锐的高光。W4 换 PBR 时，这里的「暗 + 光滑」对应 albedo 和 roughness。
in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

layout(binding = 0) uniform sampler2D uStain;  // 液膜厚度 mm（R16F）

uniform vec3 uColor;
uniform vec3 uLightDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uCamPos;
uniform vec3 uSoupColor;
uniform float uHalfWidth;   // 箱底半宽 m
uniform float uSaturate;    // 液膜厚度达到它时湿度约 63%（mm）
uniform float uDarken;      // 全湿时 albedo 乘以它
uniform float uTint;        // 全湿时混入多少汤色
uniform float uGloss;       // 全湿时的高光强度
uniform float uShininess;   // 高光指数

// 值噪声：让湿痕的边缘不是完美的高斯轮廓，更像液体在粗糙表面上浸开
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}

void main() {
    vec3 n = normalize(vNormal);
    float wet = 0.0;
    if (n.y > 0.5) {  // 只有朝上的面（箱底顶面）会湿
        vec2 uv = vWorldPos.xz / (2.0 * uHalfWidth) + 0.5;
        float film = texture(uStain, uv).r;
        float grain = 0.5 * noise(vWorldPos.xz * 90.0) + 0.5 * noise(vWorldPos.xz * 260.0);
        wet = 1.0 - exp(-film * (0.55 + 0.9 * grain) / max(uSaturate, 1e-3));
    }

    vec3 albedo = mix(uColor, uColor * uDarken, wet);
    albedo = mix(albedo, albedo * uSoupColor * 1.6, uTint * wet);

    float diffuse = max(dot(n, uLightDir), 0.0);
    vec3 ambient = mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5);
    vec3 color = albedo * (ambient + uSunColor * diffuse);

    // Blinn-Phong 高光：只有湿的地方才有
    vec3 v = normalize(uCamPos - vWorldPos);
    vec3 h = normalize(v + uLightDir);
    color += uSunColor * uGloss * wet * pow(max(dot(n, h), 0.0), uShininess);
    fragColor = vec4(color, 1.0);
}
