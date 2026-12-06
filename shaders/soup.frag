#version 450 core
// 汤面着色（T006；修订 1：随水深变透、弯月面；修订 2：本体颜色与波纹脱钩、镜面反射）。
//
// 一个像素的颜色由两部分相加：
//   ① 汤的本体颜色：光进到汤里、被散射出来的颜色。它只和水深有关（Beer–Lambert：越深越不透明、越浓），
//      和汤面这一小块朝哪边几乎无关，所以**不用波纹的法线算明暗**。
//   ② 汤面的镜面反射：汤面像一面镜子，反射光源（高光）和保温箱的内部（倒影）。
//      反射多少由 Fresnel 决定：正对着看只有约 2%，斜着看反射得多。
// 波纹没有单独的贴图：它就是网格本身的起伏。波纹让法线偏转，倒影和高光跟着扭动，这是看出波纹的线索。
// 修订 1 用波纹的法线算漫反射（Lambert），每道波纹一面亮一面暗，像一张起皱的哑光的膜，所以改掉了。
// 折射（透过汤面看到的碗底会错位）留到 W4。
// T019：颜色解码成线性、输出 HDR（之后统一色调映射）。uSunColor 现在是辐照度 E（PBR 的约定），
// 这里的 Lambert 和高光没有 1/π，所以用 E/π；着色模型本身没改（液体着色卡再改）。
#include "common/color.glsl"
#include "common/shadow.glsl"

in vec3 vWorldPos;  // 箱子坐标系（原点在箱子中心，y 向上）
in vec3 vNormal;
in float vDepth;    // 这个像素处的水深 m（顶点着色器传来，三角形内线性插值）
out vec4 fragColor;

uniform vec3 uColor;          // 汤色（sRGB）
uniform vec3 uLightDir;       // 指向光源的单位向量
uniform vec3 uSunColor;
uniform vec3 uFillDir;        // T021：箱内补光灯（不投影子）。颜色为 0 时不算
uniform vec3 uFillColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uCamPos;
uniform float uAlpha;         // 很深的地方的不透明度（上限）
uniform float uClarity;       // 清澈度 m：水深等于它时，不透明度达到上限的 63%
uniform float uDeepDarken;    // 深处的颜色乘以它（< 1：越深越浓）
uniform float uRippleShade;   // 本体颜色跟着波纹法线变明暗的比例：0 = 完全不跟，1 = 修订 1 的 Lambert
uniform float uMeniscus;      // 弯月面强度：水线处汤面沿碗壁上翘的坡度
uniform float uMeniscusDepth; // 弯月面的范围 m：水深小于它的地方才上翘
uniform float uRimRadius;     // 碗沿外缘的半径：再往外不画
uniform vec2 uBowlCenter;     // 碗心（水平面 x、z）
uniform float uSpecular;      // 高光强度
uniform float uShininess;     // 高光指数：越大光斑越小
uniform float uReflectSky;    // 倒影里箱口外（天空、灯）的亮度；被照亮的白色物体 ≈ 1
uniform float uReflectWall;   // 倒影里箱壁的亮度
uniform float uReflectSoft;   // 箱口边缘在倒影里的模糊宽度 m
uniform float uBoxHalf;       // 箱内半宽 m（箱口是边长 2·uBoxHalf 的正方形）
uniform float uBoxTop;        // 箱口的高度 m（箱子坐标系）

// 水正对着看的反射率 F0 = ((n−1)/(n+1))²，折射率 n = 1.33 → 0.02
const float kF0 = 0.02;
// 高光和倒影在水线处的淡出范围 m：水深从 0 到它，反射从无到有（免得水线上有一条硬边）
const float kEdgeFade = 0.0004;

// 从 p 点沿方向 d 看出去，看到的亮度：打到箱口是亮的，打到箱壁是暗的。
// 保温箱是个长方体，箱口在平面 y = uBoxTop 上。光线 p + t·d 到达这个平面时 t = (uBoxTop − p.y) / d.y，
// 落点的 x、z 都在 ±uBoxHalf 以内就是从箱口出去了，否则中途已经撞上了箱壁。
float boxRadiance(vec3 p, vec3 d) {
    if (d.y <= 1e-4) return uReflectWall;  // 朝下或水平：看到的是箱壁、箱底
    float t = (uBoxTop - p.y) / d.y;
    vec2 hit = p.xz + t * d.xz;
    float outside = max(abs(hit.x), abs(hit.y)) - uBoxHalf;  // < 0：落在箱口里面
    return mix(uReflectSky, uReflectWall, smoothstep(-uReflectSoft, uReflectSoft, outside));
}

void main() {
    // 没有汤的地方不画：水深 ≤ 0（汤面在碗壁以下），或者已经在碗沿外面
    if (vDepth <= 0.0) discard;
    vec2 radial = vWorldPos.xz - uBowlCenter;
    float r = length(radial);
    if (r > uRimRadius) discard;

    // ---- 法线 ----
    // n0：网格的法线（波纹）。n：再加上弯月面的法线，镜面反射用它。
    // 弯月面（meniscus）：能浸润碗壁的液体在水线处会沿壁往上爬一小段，汤面在那里是上翘的凹面。
    // 这段只有两三毫米，比格子还小，模拟里没有。这里只改法线：越靠近水线（水深越小），
    // 法线越往碗心偏，相当于汤面朝碗壁方向升高。倒影和高光因此在水线上形成一道细亮边。
    vec3 n0 = normalize(vNormal);
    // onWall：这里是不是「贴着碗壁往上冲的一薄层汤」（水深小，而且表面和碗壁一样陡）。
    // 0 = 汤的主体，1 = 贴壁的薄层。薄层不做弯月面，也不反射（它的法线噪点多，反射出来是碎斑）。
    float onWall = (1.0 - smoothstep(0.80, 0.93, n0.y)) * (1.0 - smoothstep(0.001, 0.003, vDepth));
    float men = uMeniscus * (1.0 - smoothstep(0.0, uMeniscusDepth, vDepth)) * (1.0 - onWall);
    vec3 n = n0;
    if (r > 1e-5) n = normalize(n0 - men * vec3(radial.x, 0.0, radial.y) / r);

    // ---- ① 本体颜色：随水深变透、变浓（Beer–Lambert 定律）----
    // 光穿过厚度 d 的液体，剩下 e^(−d/ℓ)，被挡掉 1 − e^(−d/ℓ)，ℓ 是「清澈度」。
    // 所以浅的地方透明（能看到碗），深的地方不透明；一样的规律也让深处的颜色更浓。
    // 水深 → 0 时不透明度连续地 → 0：汤的边缘是一段连续的过渡，中间没有台阶
    //（修订 1 在这里给薄水膜留了一个最低着色量，形成一圈深浅不变的淡色环，看起来像另一层液体）。
    float alpha = uAlpha * (1.0 - exp(-vDepth / uClarity));
    vec3 base = srgbToLinear(uColor) * mix(1.0, uDeepDarken, 1.0 - exp(-vDepth / (4.0 * uClarity)));
    // 受光量用「压平」的法线算：uRippleShade = 0 时就是朝上的法线，整片汤受光一样
    vec3 nBody = normalize(mix(vec3(0.0, 1.0, 0.0), n0, uRippleShade));
    float diffuse = max(dot(nBody, uLightDir), 0.0);
    vec3 ambient = mix(uAmbientGround, uAmbientSky, nBody.y * 0.5 + 0.5);
    // T021：碗沿、薯条投在汤面上的影子只挡灯直射的两项（本体的漫反射、高光），倒影和环境光不变。
    // 补光灯（T021）不投影子：它的漫反射和高光不乘 vis
    float vis = sunShadow(vWorldPos, n0, uLightDir);
    vec3 sunE = uSunColor / 3.14159265 * vis;  // T019：E/π
    vec3 fillE = uFillColor / 3.14159265;
    float fillDiffuse = max(dot(nBody, uFillDir), 0.0);
    bool fill = dot(uFillColor, vec3(1.0)) > 0.0;
    vec3 body = base * (ambient + sunE * diffuse + fillE * fillDiffuse);

    // ---- ② 镜面反射 ----
    vec3 v = normalize(uCamPos - vWorldPos);              // 指向相机
    float isMirror = smoothstep(0.0, kEdgeFade, vDepth) * (1.0 - onWall);  // 这里有没有一块能当镜子的汤面
    // 高光（Blinn-Phong）：光源的倒影。半程向量 h = normalize(L + V)，亮度 ∝ (N·h)^shininess
    vec3 h = normalize(uLightDir + v);
    float spec = pow(max(dot(n, h), 0.0), uShininess) * uSpecular;
    vec3 specLight = sunE * spec;
    if (fill) specLight += fillE * pow(max(dot(n, normalize(uFillDir + v)), 0.0), uShininess) * uSpecular;
    // 倒影：把视线按法线反射（reflect），沿反射方向看出去，看它打到箱口还是箱壁
    // Fresnel（Schlick 近似）：F = F0 + (1 − F0)·(1 − cosθ)^5，θ 是视线和法线的夹角
    float cosV = max(dot(n, v), 0.0);
    float fresnel = kF0 + (1.0 - kF0) * pow(1.0 - cosV, 5.0);
    float mirror = fresnel * boxRadiance(vWorldPos, reflect(-v, n));
    vec3 reflection = (specLight + vec3(mirror)) * isMirror;

    // 预乘 alpha 输出：混合公式是 结果 = 输出.rgb + (1 − 输出.a)·已有颜色。
    // 本体颜色按 alpha 盖上去；反射发生在表面，和汤有多透明无关，所以直接加上去，
    // 这样很浅的水线处也有亮边。
    fragColor = vec4(body * alpha + reflection, alpha);
}
