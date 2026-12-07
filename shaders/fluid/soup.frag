#version 450 core
layout(binding=0) uniform sampler2D uSceneDepth;
layout(binding=1) uniform sampler2D uFluidDepth;
uniform vec2 uSize;
uniform mat4 uInvProj, uView;
uniform float uPass, uRimRadius;
in vec3 vPos, vWorld, vNormal;
in float vDepth;
layout(location=0) out float result;
void main() {
    if (vDepth <= 0.0 || length(vWorld.xz) > uRimRadius) discard;
    vec2 uv = gl_FragCoord.xy/uSize;
    float solid = texture(uSceneDepth, uv).r;
    if (gl_FragCoord.z >= solid) discard;
    if (uPass < 0.5) { result = -vPos.z; return; }
    float front = texture(uFluidDepth, uv).r;
    if (front <= 0.0 || -vPos.z - front > 0.008) discard;
    vec4 sp = uInvProj * vec4(uv*2.0-1.0, solid*2.0-1.0, 1.0);
    // 到真实可见固体的光程；近水线以垂直水深限制，避免边缘虚构厚度。
    float chord = max(0.0, length(sp.xyz/sp.w) - length(vPos));
    float verticalCos = abs(dot(normalize(-vPos), mat3(uView)*vec3(0.0,1.0,0.0)));
    result = min(chord, vDepth / max(verticalCos, 0.2));
}
