#version 450 core
// 实例化版本的 lambert.frag（T010）：Lambert 漫反射 + 半球环境光 + 指数雾，颜色来自实例数据。
// uOverrideAlpha > 0 时整体换成 uOverrideColor、透明度 uOverrideAlpha（俯视调试视图里标出被剔除的楼房）。
// uUnlit > 0.5 时不算光照和雾（T015：亮着的灯格）。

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
// T015：= 1 时是「自己发光」的东西（亮着的红绿灯格）：不算光照、不加雾，颜色原样输出。
// 默认 0（没设过的 uniform 是 0），其他物体的画法不变
uniform float uUnlit;
// T016：= 1 时双面光照（dream car 的曲面片法线有的朝里，原作业用 GL_LIGHT_MODEL_TWO_SIDE）：
// 法线背对相机时翻过来。默认 0，其他物体不变
uniform float uTwoSided;

void main() {
    if (uUnlit > 0.5) {
        fragColor = vec4(vColor, 1.0);
        return;
    }
    vec3 n = normalize(vNormal);
    if (uTwoSided > 0.5 && dot(n, uCamPos - vWorldPos) < 0.0) n = -n;
    float diffuse = max(dot(n, uLightDir), 0.0);
    vec3 ambient = mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5);
    vec3 albedo = uOverrideAlpha > 0.0 ? uOverrideColor : vColor;
    vec3 color = albedo * (ambient + uSunColor * diffuse);

    float dist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-uFogDensity * dist);
    fragColor = vec4(mix(color, uFogColor, fog), uOverrideAlpha > 0.0 ? uOverrideAlpha : 1.0);
}
