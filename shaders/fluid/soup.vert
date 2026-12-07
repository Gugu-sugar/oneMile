#version 450 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
layout(location=2) in float aDepth;
uniform mat4 uView, uProj;
out vec3 vPos;
out vec3 vWorld;
out vec3 vNormal;
out float vDepth;
void main() {
    vPos = (uView * vec4(aPos, 1.0)).xyz;
    vWorld = aPos; vNormal = aNormal; vDepth = aDepth;
    gl_Position = uProj * vec4(vPos, 1.0);
}
