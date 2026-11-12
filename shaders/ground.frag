#version 450 core
// 地面：不用贴图，在片元着色器里按世界坐标「算」出网格线（程序化纹理）。
// 每米一条细线，每 10 米一条粗线，便于用眼睛估计车速和距离。

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;        // 地面底色
uniform vec3 uLineColor;    // 网格线颜色
uniform vec3 uLightDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uCamPos;
uniform vec3 uFogColor;
uniform float uFogDensity;

// 离最近网格线有多远，以「像素」为单位。fwidth(p) 是相邻像素之间 p 变化了多少，
// 用它做分母，线宽在屏幕上就恒定为约 1 像素，远处也不会闪烁成一片（一种简易抗锯齿）。
float gridLine(vec2 p, float spacing) {
    vec2 q = p / spacing;
    vec2 d = abs(fract(q - 0.5) - 0.5) / fwidth(q);
    return 1.0 - clamp(min(d.x, d.y), 0.0, 1.0);
}

void main() {
    vec2 p = vWorldPos.xz;
    float minor = gridLine(p, 1.0) * 0.35;
    float major = gridLine(p, 10.0);
    vec3 albedo = mix(uColor, uLineColor, max(minor, major));

    vec3 n = normalize(vNormal);
    float diffuse = max(dot(n, uLightDir), 0.0);
    vec3 ambient = mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5);
    vec3 color = albedo * (ambient + uSunColor * diffuse);

    float dist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-uFogDensity * dist);
    fragColor = vec4(mix(color, uFogColor, fog), 1.0);
}
