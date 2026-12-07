#version 450 core
layout(binding=0) uniform sampler2D uSceneDepth;
layout(binding=1) uniform sampler2D uFluidDepth;
uniform mat4 uInvProj, uProj;
uniform vec2 uSize;
uniform float uPass, uRadiusScale;
flat in vec3 vCenter;
flat in float vRadius;
layout(location=0) out float result;
void main() {
    vec2 uv = gl_FragCoord.xy / uSize;
    vec4 farP = uInvProj * vec4(uv * 2.0 - 1.0, 1.0, 1.0);
    vec3 ray = normalize(farP.xyz / farP.w);
    float b = dot(ray, vCenter);
    float d = b*b - dot(vCenter, vCenter) + vRadius*vRadius;
    if (d <= 0.0) discard;
    float a = max(b - sqrt(d), 0.0), z = b + sqrt(d);
    vec3 hit = ray * a;
    vec4 clip = uProj * vec4(hit, 1.0);
    float depth = clip.z / clip.w * 0.5 + 0.5;
    float solid = texture(uSceneDepth, uv).r;
    if (depth >= solid || depth <= 0.0 || depth >= 1.0) discard;
    gl_FragDepth = depth;
    if (uPass < 0.5) { result = -hit.z; return; }
    // 只累积可见前层附近的厚度，不能把隔着碗壁的远层也吸收到前层里。
    float front = texture(uFluidDepth, uv).r;
    if (front <= 0.0 || -hit.z - front > max(4.0*vRadius, 0.008)) discard;
    vec4 sp = uInvProj * vec4(uv*2.0-1.0, solid*2.0-1.0, 1.0);
    float solidT = length(sp.xyz / sp.w);
    // 半径扩大只为采样重叠；光学体积按 scale³ 归一，避免水量随渲染半径凭空增加。
    result = max(0.0, min(z, solidT) - a) / pow(uRadiusScale, 3.0);
}
