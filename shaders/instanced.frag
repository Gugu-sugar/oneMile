#version 450 core
// 实例化版本的 lambert.frag（T010）：Lambert 漫反射 + 半球环境光 + 指数雾，颜色来自实例数据。
// uOverrideAlpha > 0 时整体换成 uOverrideColor、透明度 uOverrideAlpha（俯视调试视图里标出被剔除的楼房）。

in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;
out vec4 fragColor;

uniform vec3 uLightDir;
uniform vec3 uSunColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uCamPos;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform vec3 uOverrideColor;
uniform float uOverrideAlpha;

void main() {
    vec3 n = normalize(vNormal);
    float diffuse = max(dot(n, uLightDir), 0.0);
    vec3 ambient = mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5);
    vec3 albedo = uOverrideAlpha > 0.0 ? uOverrideColor : vColor;
    vec3 color = albedo * (ambient + uSunColor * diffuse);

    float dist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-uFogDensity * dist);
    fragColor = vec4(mix(color, uFogColor, fog), uOverrideAlpha > 0.0 ? uOverrideAlpha : 1.0);
}
