#version 450 core
layout(location=0) in vec4 aPosRadius;
uniform mat4 uView, uProj;
flat out vec3 vCenter;
flat out float vRadius;
void main() {
    vCenter = (uView * vec4(aPosRadius.xyz, 1.0)).xyz;
    vRadius = aPosRadius.w;
    vec2 corner = vec2(gl_VertexID & 1, (gl_VertexID >> 1) & 1) * 2.0 - 1.0;
    // 略放大包围片，真实轮廓由透视射线/球相交决定；不使用平面 Z-buffer 冒充球深度。
    gl_Position = uProj * vec4(vCenter + vec3(corner * vRadius * 1.5, 0.0), 1.0);
}
