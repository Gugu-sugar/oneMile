#version 450 core
#include "common/color.glsl"
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
layout(location=2) in mat4 aModel;
layout(location=6) in vec3 aColor;
uniform mat4 uViewProj;
out vec3 vWorldPos, vNormal, vColor, vLocal;
flat out vec3 vSize, vCenter;
void main() {
    vec4 world = aModel * vec4(aPos, 1.);
    vWorldPos = world.xyz;
    vNormal = mat3(transpose(inverse(aModel))) * aNormal;
    vColor = srgbToLinear(aColor);
    vLocal = aPos;
    vCenter = aModel[3].xyz;
    vSize = vec3(length(aModel[0].xyz), length(aModel[1].xyz), length(aModel[2].xyz));
    gl_Position = uViewProj * world;
}
