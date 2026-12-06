// T021：阴影图采样（shadow mapping）。原理见 docs/algorithms/shadow-mapping.md，C++ 一侧见 src/gfx/shadow.h。
//
// 用法：#include "common/shadow.glsl"，然后
//   main() 开头：if (uShadowPass > 0.5) return;        // 阴影 pass 只要深度，跳过所有着色
//   float vis = sunShadow(vWorldPos, n, uLightDir);      // 0 = 太阳完全被挡，1 = 完全受光
//   vec3 c = shadePbr(albedo, rough, metal, n, v, vis);  // 只有太阳直射那一项乘 vis
// uniform 由 C++ 的 gfx::setShadowUniforms 设置；没设过时 uShadowOn = 0，sunShadow() 恒为 1（不影响旧画面）。
// 保温箱里的补光灯（pbr.glsl 的 fillPbr）不投影子，不用这里的任何东西。

layout(binding = 5) uniform sampler2DShadow uShadowMap;  // 深度比较模式：texture() 直接返回比较结果
uniform mat4 uShadowViewProj;      // 世界 → 光的裁剪空间（正交投影）
uniform float uShadowOn;           // 1 = 有阴影
uniform float uShadowPass;         // 1 = 正在画阴影图（只写深度）
uniform float uShadowTexel;        // 一个纹素在世界里多宽 m
uniform float uShadowNormalOffset; // 法线偏移：沿法线外推几个纹素
uniform float uShadowBias;         // 深度偏移（[0,1] 深度值）
uniform float uShadowPcf;          // PCF 的采样间距（纹素）

// 太阳可见度。N：表面法线（已归一化，朝向相机那一面），L：指向太阳的单位向量。
float sunShadow(vec3 worldPos, vec3 N, vec3 L) {
    if (uShadowOn < 0.5) return 1.0;
    // ---- 偏移：防止「自阴影条纹」（shadow acne）----
    // 阴影图一个纹素盖住了表面的一小块。表面和光线斜着时，这一小块各处的真实深度不同，
    // 而图里只存了一个值，于是表面上一半的点「比记录的远」→ 误判为被自己挡住，出现一道道条纹。
    // ① 法线偏移：采样点沿法线往外推，推到「这一小块」之外。越斜（N·L 越小）推得越多。
    // ② 深度偏移：再减一个很小的常数，吃掉浮点误差。
    // 偏移太大，影子会和物体脱开（peter panning：物体像悬空），所以两样都只给刚刚够的量。
    float cosL = clamp(dot(N, L), 0.0, 1.0);
    float slope = sqrt(1.0 - cosL * cosL);  // sinθ：表面越斜越大
    vec3 p = worldPos + N * (uShadowTexel * uShadowNormalOffset * (0.3 + slope));
    vec4 c = uShadowViewProj * vec4(p, 1.0);
    vec3 s = c.xyz / c.w * 0.5 + 0.5;  // NDC [-1,1] → 纹理坐标和深度 [0,1]
    if (s.z >= 1.0) return 1.0;        // 比远平面还远：图里没有它
    s.z -= uShadowBias;

    // ---- PCF（percentage-closer filtering）：周围 3×3 个点各比较一次，取受光的比例 ----
    // 注意是「先比较、再平均」：对深度取平均再比较是错的（深度不能插值，楼顶和地面平均出来是半空中）。
    // 每次 texture() 硬件已经比较了 2×2 个纹素并双线性混合，所以 9 次采样相当于 4×4 纹素的软边。
    vec2 texel = vec2(uShadowPcf) / vec2(textureSize(uShadowMap, 0));
    float lit = 0.0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) lit += texture(uShadowMap, vec3(s.xy + vec2(x, y) * texel, s.z));
    lit /= 9.0;

    // ---- 边缘渐隐：阴影图只覆盖玩家周围一块，最外面 10% 慢慢过渡到「无阴影」，不留一条硬线 ----
    vec2 edge = abs(s.xy - 0.5) * 2.0;  // 0 = 中心，1 = 图的边
    float fade = smoothstep(0.9, 1.0, max(edge.x, edge.y));
    return mix(lit, 1.0, fade);
}
