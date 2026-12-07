#version 450 core
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"
layout(binding=0) uniform sampler2D uDepth;
layout(binding=1) uniform sampler2D uThickness;
layout(binding=2) uniform sampler2D uBackground;
layout(binding=3) uniform sampler2D uSceneDepth;
uniform mat4 uInvProj, uInvView, uProj;
uniform vec2 uSize;
uniform vec3 uColor;
uniform float uClarity;
uniform float uScatter;     // splash.ssfr_scatter：被吸收的光里按汤的颜色散射回来的比例
uniform float uRefract;     // splash.ssfr_refract：折射偏移 = 厚度 × 它
uniform float uRefractMax;  // splash.ssfr_refract_max_mm：折射偏移上限 m
in vec2 vUV;
out vec4 fragColor;
vec3 eyePoint(vec2 uv, float z) {
    vec4 p = uInvProj * vec4(uv*2.0-1.0, 1.0, 1.0);
    return p.xyz * (-z / p.z);
}
vec3 adjacent(vec2 offset, float z) {
    vec2 uv = vUV+offset/uSize;
    float other = texture(uDepth, uv).r;
    if (other <= 0.0 || abs(other-z) > 0.015) other = z;
    return eyePoint(uv, other);
}
vec3 liquidSpec(vec3 n, vec3 v, vec3 l, vec3 energy, float rough) {
    vec3 halfV = normalize(v+l);
    float nv=max(dot(n,v),1e-4), nl=max(dot(n,l),0.0);
    float nh=max(dot(n,halfV),0.0), hv=max(dot(halfV,v),0.0);
    vec3 f=vec3(0.02)+(1.0-0.02)*pow(1.0-hv,5.0);
    float k=(rough+1.0)*(rough+1.0)/8.0;
    float geom=nv/(nv*(1.0-k)+k)*nl/max(nl*(1.0-k)+k,1e-4);
    return energy*f*distributionGGX(nh,rough*rough)*geom/(4.0*nv);
}
void main() {
    float z=texture(uDepth,vUV).r;
    if (z<=0.0) discard;
    vec3 pos=eyePoint(vUV,z);
    vec4 clip=uProj*vec4(pos,1.0);
    float depth=clip.z/clip.w*0.5+0.5;
    if (depth>=texture(uSceneDepth,vUV).r) discard;
    gl_FragDepth=depth;
    vec3 xp=adjacent(vec2(1,0),z)-pos, xm=pos-adjacent(vec2(-1,0),z);
    vec3 yp=adjacent(vec2(0,1),z)-pos, ym=pos-adjacent(vec2(0,-1),z);
    vec3 dx=abs(xp.z)<abs(xm.z)?xp:xm, dy=abs(yp.z)<abs(ym.z)?yp:ym;
    vec3 ne=normalize(cross(dx,dy));
    if (dot(ne,-pos)<0.0) ne=-ne;
    vec3 n=normalize(mat3(uInvView)*ne);
    vec3 world=(uInvView*vec4(pos,1.0)).xyz, v=normalize(uCamPos-world);
    // 同一表面内平滑光学厚度，减少重叠球核引起的细碎色斑；不跨独立深度层。
    float thickness=0.0, tw=0.0;
    for(int iy=-1;iy<=1;++iy) for(int ix=-1;ix<=1;++ix) {
        vec2 uv=vUV+vec2(ix,iy)/uSize;
        float nz=texture(uDepth,uv).r;
        if(nz<=0.0 || abs(nz-z)>0.006) continue;
        float w=exp(-float(ix*ix+iy*iy));
        thickness+=w*max(texture(uThickness,uv).r,0.0); tw+=w;
    }
    thickness/=max(tw,1e-8);
    if (thickness<=1e-7) discard;
    // 折射是受遮挡约束的屏幕空间近似；偏移落到前景时退回原像素。
    vec2 refractUV=clamp(vUV+ne.xy*min(thickness*uRefract,uRefractMax)/max(z,0.05),vec2(0.001),vec2(0.999));
    if (texture(uSceneDepth,refractUV).r<depth) refractUV=vUV;
    vec3 bg=texture(uBackground,refractUV).rgb;
    vec3 albedo=srgbToLinear(uColor);
    vec3 absorption=(-log(max(albedo,vec3(0.04)))+0.1)/max(uClarity,0.001);
    vec3 trans=exp(-absorption*thickness);
    float nv=max(dot(n,v),1e-4), rough=clamp(uRoughness,0.045,1.0);
    float fresnel=0.02+0.98*pow(1.0-nv,5.0);
    vec3 illumination=uIblOn>0.5 ? iblDesaturate(texture(uIrradianceMap,n).rgb)*uIblDiffuse : hemisphere(n);
    float vis=sunShadow(world,n,uLightDir);
    illumination+=(uSunColor*max(dot(n,uLightDir),0.0)*vis+uFillColor*max(dot(n,uFillDir),0.0))/PI;
    vec3 body=bg*trans+albedo*illumination*(1.0-trans)*uScatter;
    vec3 reflection=ambientPbr(vec3(0.0),rough,0.0,n,v,vec3(0.02),nv);
    reflection+=liquidSpec(n,v,uLightDir,uSunColor,rough)*vis;
    if (hasFill()) reflection+=liquidSpec(n,v,uFillDir,uFillColor,rough);
    fragColor=vec4((1.0-fresnel)*body+reflection,1.0);
}
