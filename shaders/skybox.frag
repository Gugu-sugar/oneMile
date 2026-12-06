#version 450 core
// T020：天空盒。全屏三角形（顶点着色器借用 sky.vert），每个像素把自己还原成一条视线，去 cubemap 里取颜色。
// 还原视线：像素在 NDC 里是 (x, y)，取远平面上的点 (x, y, 1)，用 (投影 × 观察) 的逆矩阵变回世界坐标，
// 再减去相机位置就是视线方向。所以相机怎么转、抬头低头，天空都钉在世界里不动（以前的天空贴在屏幕上）。
// 天空离得「无限远」：只用方向、不用位置，相机怎么移动天空都不会变近。
in vec2 vUv;
out vec4 fragColor;

layout(binding = 0) uniform samplerCube uSky;
uniform mat4 uInvViewProj;  // (投影 × 观察) 的逆
uniform vec3 uCamPos;

void main() {
    vec4 p = uInvViewProj * vec4(vUv * 2.0 - 1.0, 1.0, 1.0);
    vec3 dir = normalize(p.xyz / p.w - uCamPos);
    fragColor = vec4(textureLod(uSky, dir, 0.0).rgb, 1.0);
}
