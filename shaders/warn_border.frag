#version 450 core
// 溢出预警的红色边框：贴着画面四边一圈实色，向内再淡出一段
out vec4 fragColor;

uniform vec2 uOrigin;   // 这一格在窗口里的左下角（像素，T019：边框改画在窗口上）
uniform vec2 uSize;     // 画面尺寸（像素）
uniform float uWidth;   // 实色部分的宽度（像素）
uniform float uLevel;   // 强度 0..1
uniform vec3 uColor;

void main() {
    vec2 p = gl_FragCoord.xy - uOrigin;
    float d = min(min(p.x, uSize.x - p.x), min(p.y, uSize.y - p.y));  // 到最近一条边的距离
    float a = 1.0 - smoothstep(uWidth, uWidth * 3.5, d);
    fragColor = vec4(uColor, a * uLevel);
}
