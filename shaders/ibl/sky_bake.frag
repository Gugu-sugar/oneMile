#version 450 core
// T020：程序化天空 → cubemap 的一个面（每个面画一次全屏三角形，顶点着色器借用 sky.vert）。
// 每个像素：算出它代表的世界方向 d，按 d 的仰角在地平线色和天顶色之间渐变，再加太阳圆盘和光晕；
// 地平线以下是「被太阳照着的地面」。输出线性 HDR 亮度（辐亮度）。
// 同一个着色器烘两张图：天空盒（uSunDisk = 1，给眼睛看）和 IBL 的源图（uSunDisk = 0：
// 太阳已经是直射光、还有影子，环境图里再放一个太阳就算了两遍，影子里也会被「环境里的太阳」照亮）。
#include "common/color.glsl"
#include "common/ibl.glsl"

in vec2 vUv;
out vec4 fragColor;

uniform float uFace;          // 0..5，画的是哪个面（Shader::set 只有 float 版，按最近的整数取）
uniform vec3 uHorizon;        // 地平线颜色（sRGB，tuning sky.horizon）
uniform vec3 uZenith;         // 天顶颜色（sRGB，tuning sky.zenith）
uniform float uIntensity;     // 天空亮度倍数（sky.intensity）
uniform float uBlendPow;      // 仰角映射的指数（sky.blend_pow）：t = (仰角/90°)^它。< 1 时离地平线不远就到天顶色
uniform vec3 uBelow;          // 地平线以下的亮度（线性，C++ 算好：地面色 × 太阳照度 / π）
uniform float uHorizonSoft;   // 地平线上下过渡的宽度（d.y 的范围，约 0.03 ≈ 1.7°）
uniform vec3 uSunDir;         // 指向太阳的单位向量
uniform vec3 uSunColor;       // 太阳颜色（线性，未乘强度）
uniform float uSunDisk;       // 太阳圆盘的亮度（倍数；0 = 不画圆盘）
uniform float uSunCos;        // cos(太阳的角半径)：d·L 大于它就在圆盘里
uniform float uGlow;          // 光晕的亮度（倍数）
uniform float uGlowPow;       // 光晕的集中程度：(d·L)^它，越大光晕越小

void main() {
    vec3 d = normalize(cubeDir(int(uFace + 0.5), vUv));

    // ① 天空：仰角 0（地平线）→ 90°（天顶）。和以前屏幕渐变一样在 sRGB 里插值、插值完再解码
    float elev = asin(clamp(d.y, 0.0, 1.0)) / (0.5 * PI_IBL);  // 0..1
    float t = smoothstep(0.0, 1.0, pow(elev, uBlendPow));
    vec3 sky = srgbToLinear(mix(uHorizon, uZenith, t)) * uIntensity;

    // ② 太阳光晕（大气散射的近似）：越靠近太阳越亮，颜色是太阳色。地平线以下不画（被地面挡住）
    float mu = max(dot(d, uSunDir), 0.0);
    sky += uSunColor * uGlow * pow(mu, uGlowPow);
    // 太阳圆盘：边缘用 smoothstep 柔化半个像素左右，免得锯齿
    float disk = smoothstep(uSunCos - 0.00002, uSunCos + 0.00002, dot(d, uSunDir));
    sky += uSunColor * uSunDisk * disk;

    // ③ 地平线以下：地面。和天空之间柔和过渡（地平线不是一条硬线，雾也会把它糊掉）
    float above = smoothstep(-uHorizonSoft, uHorizonSoft, d.y);
    vec3 horizon = srgbToLinear(uHorizon) * uIntensity;
    vec3 below = mix(uBelow, horizon, smoothstep(-0.25, 0.0, d.y) * 0.5);  // 越靠近地平线越像远处的雾
    fragColor = vec4(mix(below, sky, above), 1.0);
}
