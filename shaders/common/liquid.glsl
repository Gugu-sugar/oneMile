// T025 A：液体着色的公共部分（碗里的 SSFR 汤 shaders/fluid/composite.frag 和箱底液膜 shaders/box_floor.frag 共用）。
// 放在 common/pbr.glsl 之后 #include。原理见 docs/algorithms/stain.md §8。
//
// 液体 = 一层透明的电介质：
//   ① 液面反射：F0 = 0.02（水的折射率 1.33 → ((1.33 − 1)/(1.33 + 1))² ≈ 0.02），Fresnel 让掠射时反射变强；
//   ② 进入液体的光按 Beer–Lambert 定律被吸收：透过率 T = exp(−σ·路程)，σ 由汤色和清澈度算出；
//   ③ 被吸收的那部分里，有一些按汤自己的颜色散射回来（汤不是纯染料，里面有油滴和小颗粒）。

// 液面的镜面高光（Cook-Torrance，F0 = 0.02）：一盏方向光 l、辐照度 energy
vec3 liquidSpec(vec3 n, vec3 v, vec3 l, vec3 energy, float rough) {
    vec3 halfV = normalize(v+l);
    float nv=max(dot(n,v),1e-4), nl=max(dot(n,l),0.0);
    float nh=max(dot(n,halfV),0.0), hv=max(dot(halfV,v),0.0);
    vec3 f=vec3(0.02)+(1.0-0.02)*pow(1.0-hv,5.0);
    float k=(rough+1.0)*(rough+1.0)/8.0;
    float geom=nv/(nv*(1.0-k)+k)*nl/max(nl*(1.0-k)+k,1e-4);
    return energy*f*distributionGGX(nh,rough*rough)*geom/(4.0*nv);
}

// 吸收系数 σ（1/m）：汤色 albedo（线性）越暗的通道吸收越强；clarity（m）是「多深时明显变色」的尺度。
// +0.1：再白的汤也有一点吸收（不然白色通道永远完全透明）
vec3 liquidAbsorption(vec3 albedo, float clarity) {
    return (-log(max(albedo,vec3(0.04)))+0.1)/max(clarity,0.001);
}
