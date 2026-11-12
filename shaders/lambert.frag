#version 450 core
// 最简光照：Lambert 漫反射 + 半球环境光 + 距离雾。
// 就是课上 Phong 模型去掉高光项：亮度 ∝ max(N·L, 0)。

in vec3 vWorldPos;
in vec3 vNormal;
out vec4 fragColor;

uniform vec3 uColor;          // 物体颜色（漫反射率）
uniform vec3 uLightDir;       // 指向太阳的单位向量（世界坐标）
uniform vec3 uSunColor;       // 太阳光颜色和强度
uniform vec3 uAmbientSky;     // 朝上的面接收的环境光
uniform vec3 uAmbientGround;  // 朝下的面接收的环境光（地面反射）
uniform vec3 uCamPos;
uniform vec3 uFogColor;
uniform float uFogDensity;

void main() {
    vec3 n = normalize(vNormal);  // 插值后的法线长度不再是 1，要重新归一化
    float diffuse = max(dot(n, uLightDir), 0.0);
    // 半球环境光：按法线朝上的程度在「地面色」和「天空色」之间混合，比一个常数环境光更有立体感
    vec3 ambient = mix(uAmbientGround, uAmbientSky, n.y * 0.5 + 0.5);
    vec3 color = uColor * (ambient + uSunColor * diffuse);

    // 指数雾：离相机越远越接近雾色，让远处和天空自然衔接
    float dist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-uFogDensity * dist);
    fragColor = vec4(mix(color, uFogColor, fog), 1.0);
}
