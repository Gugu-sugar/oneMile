// 贴图材质的公共函数（T023）：三平面映射 + 法线贴图。被 box_mat.frag、box_floor.frag 包含。
//
// 课上的纹理映射要给每个顶点一个纹理坐标 (u, v)。我们的网格（gfx::Vertex）只有位置和法线，没有 (u, v)，
// 所以用「三平面映射」（triplanar）：沿 x、y、z 三个轴各投影一次——
//   沿 x 轴看：(u, v) = (z, y)；沿 y 轴看：(x, z)；沿 z 轴看：(x, y)，都除以 uTile（一张图覆盖多少米）。
// 表面朝哪个轴，就主要用那个轴的投影：权重 w = |n|⁴ 再归一化（4 次方让过渡带窄一些，斜面上不糊成一团）。
// 盒子（箱壁、纸盒）每个面正对一个轴，等于每个面各贴一张图；碗、薯条这种曲面在过渡带里三张图混合。
//
// 约定：纹理单元 1 = 颜色（sRGB 格式，采样出来已经是线性值），2 = 法线（线性，OpenGL 约定），3 = 粗糙度（线性）。
// 0 是湿痕，5 是阴影图，6–8 是 IBL。

layout(binding = 1) uniform sampler2D uAlbedoMap;
layout(binding = 2) uniform sampler2D uNormalMap;
layout(binding = 3) uniform sampler2D uRoughMap;

uniform float uTile;            // 一张贴图在物体上覆盖多少米
uniform float uNormalStrength;  // 法线贴图的强度：切线空间法线的 xy 乘它（0 = 平的，1 = 原图）
uniform float uRoughScale;      // 粗糙度贴图的值乘它

vec3 triWeights(vec3 n) {
    vec3 w = pow(abs(n), vec3(4.0));
    return w / (w.x + w.y + w.z);
}

vec3 triAlbedo(vec3 p, vec3 w) {
    vec3 a = texture(uAlbedoMap, p.zy / uTile).rgb * w.x;
    a += texture(uAlbedoMap, p.xz / uTile).rgb * w.y;
    a += texture(uAlbedoMap, p.xy / uTile).rgb * w.z;
    return a;
}

float triRough(vec3 p, vec3 w) {
    float r = texture(uRoughMap, p.zy / uTile).r * w.x;
    r += texture(uRoughMap, p.xz / uTile).r * w.y;
    r += texture(uRoughMap, p.xy / uTile).r * w.z;
    return r * uRoughScale;
}

// 法线贴图里存的是「切线空间」的法线：z 朝表面外，x、y 沿着纹理的 u、v 方向。解码：rgb·2 − 1。
vec3 unpackNormal(vec3 t) {
    vec3 n = t * 2.0 - 1.0;
    n.xy *= uNormalStrength;
    return normalize(n);
}

// 三平面的法线贴图（Golus 2017 的 whiteout 混合）：
//   三个投影各自的切线空间都是「投影平面的两个轴 + 那个轴本身」，所以不用切线向量：
//   把贴图法线的 xy 加到几何法线在投影平面上的两个分量上，z 乘上几何法线在那个轴上的分量，
//   再按 x / y / z 的顺序摆回去，三个结果按权重相加、归一化。
// p、n 在同一个坐标系里（箱子坐标或薯条的物体坐标），返回的法线也在那个坐标系里。
vec3 triNormal(vec3 p, vec3 n, vec3 w) {
    vec3 tx = unpackNormal(texture(uNormalMap, p.zy / uTile).rgb);
    vec3 ty = unpackNormal(texture(uNormalMap, p.xz / uTile).rgb);
    vec3 tz = unpackNormal(texture(uNormalMap, p.xy / uTile).rgb);
    tx = vec3(tx.xy + n.zy, abs(tx.z) * n.x);
    ty = vec3(ty.xy + n.xz, abs(ty.z) * n.y);
    tz = vec3(tz.xy + n.xy, abs(tz.z) * n.z);
    return normalize(tx.zyx * w.x + ty.xzy * w.y + tz.xyz * w.z);
}
