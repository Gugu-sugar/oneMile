#version 450 core
// 飞溅液团、液滴（T022，D085）：每颗一个朝向相机的小方片（公告板 billboard），沿屏幕上的速度方向拉长。
// 没有顶点缓冲：方片的四个角由 gl_VertexID 算出来；每个实例（一颗）的数据来自实例属性。
layout(location = 0) in vec4 aPosRadius;  // 中心（箱子坐标系）+ 体积等效球的半径 m
layout(location = 1) in vec4 aVel;        // 速度 m/s
layout(location = 2) in vec4 aShape;      // x = 形状种子 0..1，y = 年龄 s，z = 1 液团 / 0 溅起的液滴

uniform mat4 uViewProj;  // 箱子坐标系 → 裁剪空间
uniform vec3 uCamPos;
uniform float uStretch;   // 运动模糊的时间 s：沿速度方向多出 |v|·uStretch 的长度（快门开着时划过的距离）
uniform float uElong;     // 液团刚离开碗沿时的拉长量：长短轴比 = 1 + uElong
uniform float uWobble;    // 液团轮廓起伏的幅度（相对半径），片元着色器用；这里只用来留出方片的余量
uniform float uSigmaRho;  // 表面张力 / 密度 m³/s²：决定液团变圆、晃动有多快

const float kWobbleSum = 1.95;  // 片元着色器里三个谐波的系数之和（1 + 0.6 + 0.35）：轮廓最多鼓出 uWobble × 它

out vec2 vLocal;   // 方片上的点，相对中心，沿拉长方向、横向的距离 m
out vec2 vSemi;    // 椭圆的两个半轴 m（拉长方向含运动模糊、横向）
out vec3 vShape;   // 种子、年龄、是不是液团
out vec3 vCenter;
out vec3 vAxisA;   // 拉长方向（单位向量，在相机平面里）
out vec3 vAxisB;   // 横向
out vec3 vToCam;   // 从中心指向相机
out float vRadius;

void main() {
    // 三角形带的四个角：(-1,-1) (1,-1) (-1,1) (1,1)
    vec2 corner = vec2((gl_VertexID & 1) != 0 ? 1.0 : -1.0, (gl_VertexID & 2) != 0 ? 1.0 : -1.0);
    vec3 c = aPosRadius.xyz;
    float r = aPosRadius.w;
    float isBlob = aShape.z;
    float age = aShape.y;
    vec3 toCam = normalize(uCamPos - c);
    // 速度投影到相机平面上（去掉朝向相机的分量）：屏幕上看到的运动方向
    vec3 v = aVel.xyz;
    vec3 vp = v - dot(v, toCam) * toCam;
    float len = length(vp);
    vec3 a;
    if (len > 1e-4) {
        a = vp / len;
    } else {  // 几乎不动：随便取一个在相机平面里的方向
        vec3 ref = abs(toCam.y) < 0.99 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
        a = normalize(cross(ref, toCam));
    }
    vec3 b = cross(toCam, a);

    // 液团刚从液膜上扯下来时是长条，表面张力让它在毛细时间 τ = √(ρr³/σ) 量级内缩圆（r = 6 mm 时约 0.07 s）：
    // 长短轴比 s = 1 + uElong·e^(−age/τ)。拉长时保持体积：长半轴 r·s^(2/3)，短半轴 r·s^(−1/3)（a·b² = r³）
    float tau = sqrt(r * r * r / max(uSigmaRho, 1e-9));
    float s = 1.0 + isBlob * uElong * exp(-age / max(tau, 1e-4));
    float ra = r * pow(s, 2.0 / 3.0) + 0.5 * len * uStretch;  // 再加上运动模糊
    float rb = r * pow(s, -1.0 / 3.0);
    float margin = 1.0 + isBlob * uWobble * kWobbleSum;  // 起伏的轮廓可能鼓出椭圆，方片要留够
    vec2 ext = vec2(ra, rb) * margin;
    vec3 world = c + a * (corner.x * ext.x) + b * (corner.y * ext.y);

    vLocal = corner * ext;
    vSemi = vec2(ra, rb);
    vShape = aShape.xyz;
    vCenter = c;
    vAxisA = a;
    vAxisB = b;
    vToCam = toCam;
    vRadius = r;
    gl_Position = uViewProj * vec4(world, 1.0);
}
