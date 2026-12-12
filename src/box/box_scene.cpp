#include "box/box_scene.h"

#include <glad/gl.h>

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>

#include "box/materials.h"
#include "core/metrics.h"
#include "core/paths.h"
#include "core/tuning.h"
#include "gfx/color.h"

namespace box {
namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kG = 9.81f;

// 占位造型的颜色（不影响模拟，所以不进 tuning；T005/W4 换成正式材质）
constexpr glm::vec3 kWallColor(0.72f, 0.74f, 0.76f);   // 保温箱内衬（银灰）
constexpr glm::vec3 kFloorColor(0.55f, 0.57f, 0.60f);
constexpr glm::vec3 kBowlColor(0.93f, 0.91f, 0.86f);   // 白瓷碗
constexpr glm::vec3 kGeffColor(0.95f, 0.30f, 0.15f);   // 等效重力箭头（橙红）
constexpr glm::vec3 kRefColor(0.45f, 0.45f, 0.50f);    // 静止重力参考箭头（灰）
constexpr float kWallThickness = BoxGeometry::wallThickness;

glm::vec3 toVec3(const std::array<double, 3>& c) {
    return {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])};
}

// 箱口上方两盏灯的方向（箱子坐标系，指向灯）= normalize(x, 1, z)。
// T019 以前只有一盏，写死成 (0.3, 1, 0.5)：在箱子后上方偏右。T021 改成「主光 + 补光」：
// 主光（light_*）在左后上方、投影子；补光（fill_*）在右后上方（就是原来那盏的位置）、较弱、不投影子，只把影子里提亮
glm::vec3 boxLightDir(const char* xKey = "boxview.light_x", const char* zKey = "boxview.light_z") {
    const auto& tu = core::Tuning::instance();
    return glm::normalize(glm::vec3(static_cast<float>(tu.f(xKey)), 1.0f, static_cast<float>(tu.f(zKey))));
}

// 旋转体（lathe）：给一条剖面曲线 profile(s) → (r, y, 法线的 r 分量, 法线的 y 分量)，
// 绕 y 轴转一圈生成网格。碗的内壁、外壁、碗沿都是这样生成的。
using Profile = std::function<glm::vec4(float s)>;
void addLathe(const Profile& profile, int segments, int rings, std::vector<gfx::Vertex>& v,
              std::vector<uint32_t>& idx) {
    const auto base = static_cast<uint32_t>(v.size());
    for (int i = 0; i <= rings; ++i) {
        const glm::vec4 p = profile(static_cast<float>(i) / static_cast<float>(rings));
        for (int j = 0; j <= segments; ++j) {
            const float th = 2.0f * kPi * static_cast<float>(j) / static_cast<float>(segments);
            const float c = std::cos(th), s = std::sin(th);
            v.push_back({{p.x * c, p.y, p.x * s}, glm::normalize(glm::vec3(p.z * c, p.w, p.z * s))});
        }
    }
    const auto stride = static_cast<uint32_t>(segments + 1);
    for (int i = 0; i < rings; ++i)
        for (int j = 0; j < segments; ++j) {
            const uint32_t a = base + static_cast<uint32_t>(i) * stride + static_cast<uint32_t>(j);
            const uint32_t b = a + stride;
            idx.insert(idx.end(), {a, b, a + 1, a + 1, b, b + 1});
        }
}

// 胶囊的网格（长轴 +y）：下半球 + 圆柱 + 上半球，也是一条剖面绕 y 轴转一圈
void capsuleMeshData(float radius, float halfLen, int segments, int rings, std::vector<gfx::Vertex>& v,
                     std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    addLathe([=](float s) {
        const float third = 1.0f / 3.0f;
        if (s < third) {  // 下半球：θ 从 −90° 到 0°
            const float th = (s / third - 1.0f) * 0.5f * kPi;
            return glm::vec4(radius * std::cos(th), -halfLen + radius * std::sin(th), std::cos(th), std::sin(th));
        }
        if (s < 2.0f * third) {  // 圆柱
            const float u = (s - third) / third;
            return glm::vec4(radius, -halfLen + 2.0f * halfLen * u, 1.0f, 0.0f);
        }
        const float th = (s - 2.0f * third) / third * 0.5f * kPi;  // 上半球：θ 从 0° 到 90°
        return glm::vec4(radius * std::cos(th), halfLen + radius * std::sin(th), std::cos(th), std::sin(th));
    }, segments, rings, v, idx);
}

}  // namespace


// T024 修订（人：「薯条看起来偏圆」）：方条薯条的网格 = 圆角长方体（长轴 +y）。
// 圆角长方体 = 一个小长方体（半边长 inner = 外形半边长 − 圆角半径 c）外面包一层厚 c 的「皮」，
// 也就是小长方体和半径 c 的球的闵可夫斯基和。做法：在外形长方体的 6 个面上铺网格点 q，
// 取 q 在小长方体上的最近点 p = clamp(q, −inner, inner)，法线 n = normalize(q − p)，顶点 = p + c·n。
// 面的中间 q − p 就是面法线 × c，顶点不动；靠近棱的那一段按 inner + c·tan(角度) 取点，
// 角度均匀分布，相邻两个面各管 45°，拼起来正好是 90° 的圆角（棱上的点两边算出来完全一样，网格没有缝）。
void fryMeshData(float halfSide, float corner, float halfLen, int cornerSegs, std::vector<gfx::Vertex>& v,
                 std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    const glm::vec3 outer(halfSide, halfLen, halfSide);
    const float c = std::clamp(corner, 1e-5f, 0.999f * std::min(halfSide, halfLen));
    const glm::vec3 inner = outer - glm::vec3(c);
    // 每根轴上的取样坐标：−outer … −inner（圆角，角度均匀）… inner（中间一段，长轴多取几段给顶点着色）… outer
    const auto axisCoords = [&](int axis, int midSegs) {
        std::vector<float> s;
        const float in = inner[axis];
        for (int k = cornerSegs; k >= 1; --k)
            s.push_back(-(in + c * std::tan(0.25f * kPi * static_cast<float>(k) / static_cast<float>(cornerSegs))));
        for (int k = 0; k <= midSegs; ++k) s.push_back(-in + 2.0f * in * static_cast<float>(k) / static_cast<float>(midSegs));
        for (int k = 1; k <= cornerSegs; ++k)
            s.push_back(in + c * std::tan(0.25f * kPi * static_cast<float>(k) / static_cast<float>(cornerSegs)));
        return s;
    };
    const std::vector<float> coords[3] = {axisCoords(0, 1), axisCoords(1, 8), axisCoords(2, 1)};
    for (int axis = 0; axis < 3; ++axis) {
        const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;  // (a1, a2, axis) 是右手系 ⇒ 下面的三角形朝外
        for (int sign = -1; sign <= 1; sign += 2) {
            const auto base = static_cast<uint32_t>(v.size());
            const auto& u = coords[a1];
            const auto& w = coords[a2];
            for (float cu : u)
                for (float cw : w) {
                    glm::vec3 q(0.0f);
                    q[axis] = static_cast<float>(sign) * outer[axis];
                    q[a1] = cu;
                    q[a2] = cw;
                    const glm::vec3 p = glm::clamp(q, -inner, inner);
                    const glm::vec3 n = glm::normalize(q - p);
                    v.push_back({p + c * n, n});
                }
            const auto nw = static_cast<uint32_t>(w.size());
            for (uint32_t i = 0; i + 1 < u.size(); ++i)
                for (uint32_t j = 0; j + 1 < nw; ++j) {
                    const uint32_t a = base + i * nw + j, b = a + nw;
                    if (sign > 0) idx.insert(idx.end(), {a, b, a + 1, a + 1, b, b + 1});
                    else idx.insert(idx.end(), {a, a + 1, b, a + 1, b + 1, b});
                }
        }
    }
}

// T026 修订：月牙形煎饺网格（锅贴）。长轴 +y，躺平时本体 +z 朝下紧贴盘面（z = +radius），-z 朝上是捏合褶边脊。
// 几何特征：月牙弯曲中心线 + 平的锅贴焦底 + 饱满圆润鼓肚 + 顶部波浪状捏褶脊 + 两端微尖收口。
void dumplingMeshData(float radius, float halfLen, float widthScale, float flatScale, std::vector<gfx::Vertex>& v,
                      std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    constexpr int kSegU = 36;
    constexpr int kSegPhi = 32;
    const float L = (halfLen + radius) * 1.12f;
    const float W = radius * std::clamp(widthScale, 0.8f, 2.2f);
    const float H = 2.0f * radius * std::clamp(flatScale, 0.35f, 1.2f);
    const float ridgeH = 0.40f * H;
    const float bend = 0.44f * W;
    constexpr float kPleats = 6.0f;

    const int stride = kSegPhi + 1;
    v.resize(static_cast<size_t>((kSegU + 1) * stride));
    for (int iu = 0; iu <= kSegU; ++iu) {
        const float u = -1.0f + 2.0f * static_cast<float>(iu) / static_cast<float>(kSegU);
        const float t2 = std::max(0.0f, 1.0f - u * u);
        const float envW = std::pow(t2, 0.56f);
        const float envH = std::pow(t2, 0.42f);
        const float envR = std::pow(t2, 0.30f);
        const float xArc = bend * (1.0f / 3.0f - u * u);  // 月牙中心偏移（积分均值为 0，与碰撞居中对齐）
        const float pleatWave = std::sin(kPleats * kPi * u);
        const float shoulderWave = std::sin(kPleats * kPi * u + 0.8f);
        for (int ip = 0; ip <= kSegPhi; ++ip) {
            const float phi = -kPi + 2.0f * kPi * static_cast<float>(ip) / static_cast<float>(kSegPhi);
            const float s = std::sin(phi), c = std::cos(phi);
            const float up01 = 0.5f * (c + 1.0f);  // 0 = 锅贴底心，1 = 顶部褶边脊正中
            const float rawH = std::max(0.0f, (up01 - 0.16f) / 0.84f);
            const float hBody = H * envH * std::pow(rawH, 0.68f);
            // 横向：外弧肚子(+x)更圆鼓，顶部靠近 phi = 0 处捏薄成脊（留一定厚度避免折角自交）
            const float sideScale = s >= 0.0f ? 1.16f : 0.84f;
            const float pinch = 1.0f - 0.74f * std::exp(-(phi * phi) / (0.36f * 0.36f));
            const float bulged = std::copysign(std::pow(std::abs(s), 0.78f), s);
            const float lx = W * envW * sideScale * bulged * pinch;
            // 顶部捏合褶边脊 + 外肩斜褶（宽包络平滑过渡，确保截面单调无翻折）
            const float ridgeMask = std::exp(-(phi * phi) / (0.30f * 0.30f));
            const float shiftMask = std::exp(-(phi * phi) / (0.60f * 0.60f));
            const float hRidge = ridgeH * envR * ridgeMask * (1.0f + 0.16f * pleatWave);
            const float pleatShift = 0.14f * W * envW * shiftMask * pleatWave;
            const float shoulderMask = std::exp(-((phi - 0.55f) * (phi - 0.55f)) / (0.35f * 0.35f));
            const float pleatGroove = 0.05f * W * envW * shoulderMask * shoulderWave;

            const glm::vec3 pos(xArc + lx + pleatShift + pleatGroove, u * L, radius - (hBody + hRidge));
            v[static_cast<size_t>(iu * stride + ip)] = {pos, glm::vec3(0.0f)};
        }
    }
    idx.reserve(static_cast<size_t>(kSegU * kSegPhi * 6));
    for (int iu = 0; iu < kSegU; ++iu) {
        for (int ip = 0; ip < kSegPhi; ++ip) {
            const uint32_t a = static_cast<uint32_t>(iu * stride + ip);
            const uint32_t b = a + 1;
            const uint32_t d = a + static_cast<uint32_t>(stride);
            const uint32_t e = d + 1;
            // (d - a) 沿 +u，(b - a) 沿 +phi → cross(d - a, b - a) 朝外
            const auto addTri = [&](uint32_t i0, uint32_t i1, uint32_t i2) {
                const glm::vec3 fn = glm::cross(v[i1].pos - v[i0].pos, v[i2].pos - v[i0].pos);
                if (glm::dot(fn, fn) < 1e-18f) return;
                idx.insert(idx.end(), {i0, i1, i2});
                v[i0].normal += fn;
                v[i1].normal += fn;
                v[i2].normal += fn;
            };
            addTri(a, d, b);
            addTri(b, d, e);
        }
    }
    // 合并 phi = ±π 接缝处法线，再归一化（两端点保留各自相邻面的平滑法线，避免与底面夹角过大）
    for (int iu = 0; iu <= kSegU; ++iu) {
        const size_t i0 = static_cast<size_t>(iu * stride);
        const size_t i1 = static_cast<size_t>(iu * stride + kSegPhi);
        const glm::vec3 sum = v[i0].normal + v[i1].normal;
        v[i0].normal = v[i1].normal = sum;
    }
    for (gfx::Vertex& vx : v) {
        const float len = glm::length(vx.normal);
        vx.normal = len > 1e-12f ? vx.normal / len : glm::vec3(0.0f, 0.0f, -1.0f);
    }
}

void bowlMeshData(const BoxGeometry& g, int segments, int rings, std::vector<gfx::Vertex>& v,
                  std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    const float R = g.bowlRadius, D = g.bowlDepth, t = g.bowlThickness;
    const float yb = g.bowlBottomY(), yf = g.floorY();
    // 内壁：y = yb + a·r²，a = D/R²。曲面 F = y − a r² 的梯度是 (−2ar, 1)，指向碗里（朝上、朝中心）
    const float a = D / (R * R);
    addLathe([&](float s) {
        const float r = s * R;
        return glm::vec4(r, yb + a * r * r, -2.0f * a * r, 1.0f);
    }, segments, rings, v, idx);
    // 外壁：从箱底 yf 开始的抛物面，在 r = R+t 处与碗沿同高；法线朝外、朝下
    const float Ro = R + t, ao = (D + t) / (Ro * Ro);
    addLathe([&](float s) {
        const float r = s * Ro;
        return glm::vec4(r, yf + ao * r * r, 2.0f * ao * r, -1.0f);
    }, segments, rings, v, idx);
    // 碗沿：r 从 R 到 R+t 的平环，法线朝上
    addLathe([&](float s) { return glm::vec4(R + s * t, yb + D, 0.0f, 1.0f); }, segments, 1, v, idx);
}

BoxScene::BoxScene() {
    auto& tu = core::Tuning::instance();
    const BoxGeometry d;
    tu.def("box.inner_width", d.innerWidth, 0.2, 0.8, "保温箱内宽和内深 m");
    tu.def("box.inner_height", d.innerHeight, 0.2, 0.8, "保温箱内高 m");
    tu.def("bowl.radius", d.bowlRadius, 0.03, 0.15, "碗口内半径 m（T005 汤用同一剖面）");
    tu.def("bowl.depth", d.bowlDepth, 0.02, 0.12, "碗内深 m：内壁为抛物面 y = 碗底 + 深·(r/半径)²");
    tu.def("bowl.thickness", d.bowlThickness, 0.002, 0.02, "碗壁厚 m");
    tu.def("boxview.tail_pitch", 48.0, 35.0, 80.0, "随车观察俯角（度），调低能多看到后轮");
    tu.def("boxview.tail_yaw", 0.0, -25.0, 25.0, "随车观察左右偏角（度），0 为正后方");
    tu.def("boxview.tail_dist", 1.15, 1.1, 3.0, "随车观察距离 m，视角自动适配箱体");
    tu.def("boxview.cam_pitch", 65.0, 20.0, 89.0, "箱子视口相机的俯角（度）：越大越接近正上方俯视");
    tu.def("boxview.cam_dist", 1.15, 0.3, 2.0, "箱子视口相机到碗心的距离 m");
    tu.def("boxview.fov", 40.0, 15.0, 90.0, "箱子视口相机的垂直视角（度）");
    tu.def("boxview.arrow_len", 0.12, 0.02, 0.4, "等效重力箭头长度 m（|g_eff| = 9.81 时的长度）");
    tu.def("boxview.arrow_height", 0.10, 0.0, 0.3, "箭头起点在碗沿上方多高 m");
    const SoupParams sp;
    tu.def("soup.model", 1.0, 0.0, 1.0, "汤的模型：0 = v0 平面汤面（T005），1 = v1 浅水方程高度场（T006）。两个同时在算，随时可切换对比");
    tu.def("soup.grid_n", 64.0, 16.0, 128.0, "v1 高度场每边的格数（改了之后汤会重新装满）");
    tu.def("soup.fill", sp.fill, 0.05, 0.95, "汤的初始深度 / 碗深（填得越满越容易洒）");
    tu.def("soup.freq_scale", sp.freqScale, 0.3, 3.0, "晃动频率倍数：1 = 按物理算（v0 约 1.8 Hz，v1 约 2.0 Hz），越大晃得越快");
    tu.def("soup.damping", sp.damping, 0.0, 1.0, "汤面晃动的阻尼比 ζ：越小回摆越多、越难静止（v1 里波纹也按它衰减）");
    tu.def("soup.spill_coeff", sp.spillCoeff, 0.01, 50.0, "溢出流量系数（宽顶堰）：越大越过碗沿的汤流得越快；很大时等于瞬间倒掉");
    tu.def("soup.viscosity", sp.viscosity * 1e6, 0.0, 100.0, "v1：汤的运动黏度 mm²/s（水 ≈ 1）。只影响贴着碗壁的薄水层：越大薄层越流不动，水线越干净");
    tu.def("soup.smoothing", sp.smoothing * 1e6, 0.0, 200.0, "v1：流量平滑系数 mm²/s：抹掉一两格大小的锯齿。0 = 关；太大波纹会糊掉");
    tu.defColor("soup.color", {0.85, 0.52, 0.18}, "汤的颜色");
    tu.def("soup.alpha", 0.85, 0.0, 1.0, "汤面不透明度（v1：很深的地方的不透明度上限）");
    tu.def("soup.thin_depth", 0.0008, 0.0, 0.01, "v1：水深小于这个值（m）的地方不画，也就是不画挂在碗壁上的薄水膜。调小（如 0.00005）会画出来，是毛糙的碎片");
    tu.def("soup.clarity_mm", 4.0, 0.2, 40.0, "v1：汤的清澈度 mm：水深等于它时不透明度达到上限的 63%。越大越清（边缘透明的一圈越宽），越小越浑");
    tu.def("soup.deep_darken", 0.75, 0.3, 1.0, "v1：深处的汤色乘以它。1 = 深浅一个颜色，越小深处越浓");
    tu.def("soup.ripple_shade", 0.15, 0.0, 1.0, "v1：汤的本体颜色跟着波纹变明暗的比例。0 = 完全不跟（液体）；1 = 每道波纹一面亮一面暗（像起皱的膜，修订 1 的样子）");
    tu.def("soup.meniscus", 0.8, 0.0, 3.0, "v1：弯月面强度：水线处汤面沿碗壁上翘的坡度（只改法线）。0 = 关掉");
    tu.def("soup.meniscus_mm", 2.5, 0.2, 10.0, "v1：弯月面的范围 mm：水深小于它的地方才上翘");
    tu.def("soup.specular", 1.0, 0.0, 2.0, "v1：汤面高光（光源的倒影）强度。0 = 关掉");
    tu.def("soup.shininess", 300.0, 4.0, 1000.0, "v1：汤面高光指数，越大光斑越小越锐（液体的高光很锐）");
    tu.def("soup.reflect_sky", 3.0, 0.0, 20.0, "v1：汤面倒影里箱口外（天空、灯）的亮度，被照亮的白色物体 ≈ 1。越大倒影越亮；正对着看只反射约 2%，所以要比 1 大得多才看得见");
    tu.def("soup.reflect_wall", 0.35, 0.0, 2.0, "v1：汤面倒影里箱壁的亮度。和 reflect_sky 都调成 0 就没有倒影");
    tu.def("soup.reflect_soft_mm", 20.0, 1.0, 100.0, "v1：箱口边缘在倒影里的模糊宽度 mm（量的是箱口平面上的距离）。越小倒影的明暗分界越锐");
    tu.def("boxview.show_arrow", 1.0, 0.0, 1.0, "是否显示等效重力箭头（1 显示，0 隐藏）");
    tu.def("boxview.near_wall_alpha", 0.25, 0.0, 1.0, "靠相机那面箱壁的不透明度：1 = 实心，0 = 不画");
    tu.defColor("boxview.clear", {0.10, 0.10, 0.12}, "箱子视口背景色");
    // T019：箱内灯光和材质。以前写死在代码里（0.75、0.40、0.20，那时是 sRGB 下的数），现在是线性值
    tu.def("boxview.light_sun", 2.8, 0.0, 10.0, "箱内主光的辐照度（T019，线性）：按截图把箱内亮度对到改前。T021 起它投影子，另有一盏补光（fill_sun）");
    tu.def("boxview.light_sky", 0.22, 0.0, 2.0, "箱内环境光：朝上的面（T019，线性）。T020 起开着 boxview.ibl 时，箱口的亮度按它反推：朝上的面收到的环境光仍是这么多");
    tu.def("boxview.light_ground", 0.056, 0.0, 2.0, "箱内环境光：朝下的面（T019，线性）。T020 起开着 boxview.ibl 时就是箱壁、箱底在环境图里的亮度");
    // T020（D081）：箱内环境图 = 从碗心往外看，箱口亮、箱壁暗；碗、纸盒、薯条（以后的铝箔）用它做环境光和反射
    tu.def("boxview.ibl", 1.0, 0.0, 1.0, "1 = 箱内用烘焙的环境图做环境光和反射（T020，D081）；0 = T019 的半球光");
    tu.def("boxview.ibl_specular", 1.0, 0.0, 5.0, "箱内环境镜面反射（箱口在光滑表面上的倒影）的倍数（T020）");
    tu.def("boxview.env_soft_mm", 20.0, 1.0, 100.0, "箱内环境图里箱口边缘的模糊宽度 mm（T020，量的是箱口平面上的距离；和 soup.reflect_soft_mm 同一个意思）");
    tu.def("boxview.env_size", 128.0, 16.0, 512.0, "箱内环境图的边长（T020）");
    tu.def("boxview.rough", 0.6, 0.045, 1.0, "箱壁、箱底（干）、纸盒、薯条的粗糙度（T019；铝箔等写实材质留给材质卡）");
    tu.def("boxview.bowl_rough", 0.25, 0.045, 1.0, "白瓷碗的粗糙度（T019）：釉面比较光滑");
    // T023 箱内材质：颜色、粗糙度、法线逐像素从贴图读。贴图来源两种（D088）：程序化生成 / CC0 素材（assets/textures/）
    //   每种材料都有 *_tile（一张贴图覆盖多少米）、*_normal（法线贴图强度）、*_rough（粗糙度贴图的倍数）
    tu.def("boxmat.enabled", 1.0, 0.0, 1.0, "1 = 箱内用贴图材质（T023）；0 = 退回 T019 的纯色（boxview.rough、bowl_rough 起作用）");
    tu.def("boxmat.source", 0.0, 0.0, 1.0, "贴图来源（T023，D088）：0 = 程序化生成，1 = CC0 素材（ambientCG；薯条没有素材，两档都用程序化）");
    tu.def("boxmat.foil_set", 0.0, 0.0, 1.0, "CC0 铝箔用哪一套：0 = Foil002（褶皱细密），1 = Foil003（褶皱大而平）");
    tu.defColor("boxmat.foil_color", {0.96, 0.96, 0.97}, "铝箔的颜色 = 金属的 F0（sRGB；铝的实测反射率约 0.91–0.92，线性）");
    tu.def("boxmat.foil_tile", 0.25, 0.02, 2.0, "铝箔贴图覆盖多少米：越小褶皱越密");
    tu.def("boxmat.foil_normal", 1.0, 0.0, 4.0, "铝箔褶皱的法线强度：越大反射越碎");
    tu.def("boxmat.foil_rough", 1.0, 0.0, 3.0, "铝箔粗糙度贴图的倍数");
    // T023 第二版（人看过对比图：程序化的好看，但金属感太重；给了两张保温袋参考图）：保温袋铝膜，参数从参考图的纹理分析拟合
    tu.def("boxmat.foil_style", 1.0, 0.0, 1.0, "程序化铝箔的样式：0 = 揉皱的厨房铝箔（T023 第一版），1 = 保温袋铝膜（竖肋 + 麻点，按参考图拟合）");
    tu.def("boxmat.foil_metal", 0.8, 0.0, 1.0, "铝箔的金属度：1 = 纯金属（只反射环境，像镜子）；小一些 = 掺进漫反射（铝膜很薄、表面有比贴图还细的起伏），金属感弱、更亮");
    tu.def("boxmat.foil_rib_mm", 3.0, 0.5, 20.0, "保温袋铝膜：竖肋的周期 mm（参考图拟合约 3）；foil_tile 只决定多大一块才重复");
    tu.def("boxmat.foil_rib_bw", 0.03, 0.005, 0.5, "竖肋的频率相对带宽：越小越整齐，越大越乱（参考图拟合 0.03）");
    tu.def("boxmat.foil_rib_long_mm", 15.0, 1.0, 100.0, "长肋沿竖直方向的相关长度 mm：一道肋大约多长开始走样（参考图 9–28）");
    tu.def("boxmat.foil_rib_short_mm", 1.0, 0.2, 10.0, "短碎纹沿竖直方向的相关长度 mm（参考图 0.7–1.4）");
    tu.def("boxmat.foil_rib_long_share", 0.83, 0.0, 1.0, "肋纹里长肋占的比例（参考图 0.82–0.84）");
    tu.def("boxmat.foil_rib_slope", 0.3, 0.0, 1.0, "竖肋的起伏（RMS 坡度）：越大反光越碎、明暗对比越强（和麻点 1 : 1.5 时麻点占比和参考图一样）");
    tu.def("boxmat.foil_speck_mm", 0.8, 0.2, 5.0, "麻点（细碎小皱）的尺度 mm（参考图约 0.7–1.0）");
    tu.def("boxmat.foil_speck_slope", 0.45, 0.0, 1.0, "麻点的起伏（RMS 坡度）");
    tu.def("boxmat.foil_wave_mm", 12.0, 2.0, 100.0, "大褶皱（横着的一条条鼓包）的尺度 mm（参考图目测，没有拟合）");
    tu.def("boxmat.foil_wave_slope", 0.06, 0.0, 0.5, "大褶皱的起伏（RMS 坡度）");
    tu.def("boxmat.foil_rough_base", 0.3, 0.02, 1.0, "保温袋铝膜底子的粗糙度；远处按褶皱自动变粗（粗糙度 mip 链），不会远看成镜子");
    tu.def("boxmat.wet_cover", 0.85, 0.0, 1.0, "全湿时汤膜盖住铝箔的程度：1 = 完全看不到金属，只剩汤膜");
    tu.defColor("boxmat.bowl_color", {0.96, 0.95, 0.92}, "瓷碗釉面的颜色（sRGB）");
    tu.def("boxmat.bowl_tile", 0.2, 0.02, 2.0, "瓷碗贴图覆盖多少米");
    tu.def("boxmat.bowl_normal", 1.0, 0.0, 4.0, "瓷碗釉面起伏（橘皮）的法线强度");
    tu.def("boxmat.bowl_rough", 1.0, 0.0, 3.0, "瓷碗粗糙度贴图的倍数");
    tu.defColor("boxmat.band_color", {0.16, 0.30, 0.62}, "碗沿下装饰色带的颜色（sRGB）");
    tu.def("boxmat.band_below_mm", 7.0, 0.0, 40.0, "色带中心在碗沿下方多少 mm");
    tu.def("boxmat.band_mm", 4.0, 0.0, 20.0, "色带宽度 mm（0 = 没有色带）");
    tu.defColor("boxmat.tray_stripe", {0.97, 0.93, 0.80}, "纸盒外面竖条纹的颜色（底色是 fries.tray_color）");
    tu.defColor("boxmat.tray_inside", {0.93, 0.91, 0.86}, "纸盒里面（白纸）的颜色");
    tu.def("boxmat.stripe_mm", 18.0, 2.0, 100.0, "纸盒竖条纹的周期 mm");
    tu.def("boxmat.stripe_duty", 0.35, 0.0, 1.0, "条纹占一个周期的比例（0 = 没有条纹）");
    tu.def("boxmat.paper_tile", 0.15, 0.02, 2.0, "纸贴图覆盖多少米");
    tu.def("boxmat.paper_normal", 1.0, 0.0, 4.0, "纸纤维的法线强度");
    tu.def("boxmat.paper_rough", 1.0, 0.0, 3.0, "纸粗糙度贴图的倍数");
    tu.def("boxmat.fry_variation", 0.12, 0.0, 0.5, "每根薯条颜色深浅的随机差异（±比例；按编号算，只影响画面）");
    tu.def("boxmat.fry_tip_dark", 0.72, 0.2, 1.0, "薯条两头炸得更深：最尖端的颜色倍数");
    tu.def("boxmat.fry_shape", 1.0, 0.0, 1.0, "薯条画成什么样（只影响画面，碰撞一直是胶囊）：1 = 方条（T024 修订），0 = 胶囊（T023 以前）");
    tu.def("boxmat.fry_side", 0.88, 0.5, 1.0, "方条薯条截面的半边长 ÷ 胶囊半径（1 = 方条和胶囊一样宽，四个棱比胶囊多出约 1.2 mm；默认 0.88 时约 0.5 mm）");
    tu.def("boxmat.fry_corner", 0.3, 0.05, 1.0, "方条薯条棱上的圆角半径 ÷ 截面半边长（1 = 又变回圆的）");
    tu.def("boxmat.fry_end", 0.7, 0.0, 1.0, "方条薯条两头切平的位置：比胶囊圆柱段多出去 胶囊半径 × 它");
    tu.def("boxmat.fry_tile", 0.03, 0.005, 0.5, "薯条表面贴图覆盖多少米");
    tu.def("boxmat.fry_normal", 1.0, 0.0, 4.0, "薯条表面竖纹、小坑的法线强度");
    tu.def("boxmat.fry_rough", 2.4, 0.0, 3.0, "薯条粗糙度贴图的倍数（T024 修订，人：「薯条表面是漫反射」：贴图 0.42–0.67 × 2.4 ≥ 1，到处都是最粗糙、不反光）");
    // T021 箱内阴影：主光（方向光）配一张独立的阴影图，正交投影罩住整个箱子；补光不投影子
    tu.def("boxview.shadow_enabled", 1.0, 0.0, 1.0, "1 = 箱内的灯投影子（T021）：碗、纸盒、薯条、箱壁投在箱底、碗和汤面上");
    tu.def("boxview.shadow_size", 2048.0, 256.0, 4096.0, "箱内阴影图边长（纹素，T021）。箱子约 0.75 m 见方，2048 时一个纹素约 0.4 mm");
    tu.def("boxview.shadow_normal_offset", 1.5, 0.0, 8.0, "箱内阴影的法线偏移（纹素，T021），含义同 shadow.normal_offset");
    tu.def("boxview.shadow_bias_mm", 0.3, 0.0, 5.0, "箱内阴影的深度偏移 mm（T021）");
    tu.def("boxview.shadow_pcf", 1.5, 0.0, 4.0, "箱内阴影的 PCF 采样间距（纹素，T021）：越大影子边越软");
    tu.def("boxview.light_x", -0.3, -2.0, 2.0, "箱内主光的方向（T021 挪进 tuning）：灯 = normalize(x, 1, z)。x < 0 灯偏左，影子往右落；T019 是 0.3（偏右），T021 改到左边，纸盒和薯条才不在右壁的影子里");
    tu.def("boxview.light_z", 0.5, -2.0, 2.0, "箱内主光的方向：z > 0 灯偏后（靠相机），影子往前（车头方向）落");
    tu.def("boxview.fill_sun", 0.8, 0.0, 10.0, "箱内补光的辐照度（T021，线性）：不投影子，只把主光的影子和背光面提亮。0 = 没有补光（和 T019 一样只有一盏灯）");
    tu.def("boxview.fill_x", 0.3, -2.0, 2.0, "箱内补光的方向（T021）：灯 = normalize(x, 1, z)，默认在主光的另一侧（就是 T019 那盏灯的位置）");
    tu.def("boxview.fill_z", 0.5, -2.0, 2.0, "箱内补光的方向：z > 0 灯偏后（靠相机）");
    tu.def("boxview.shadow_back_wall", 0.0, 0.0, 1.0, "靠相机的后壁投不投影子（T021）：它是剖开给人看的那面（半透明）。1 = 投：灯在后上方，影子会盖住近处半个箱子和薯条");
    const FriesParams fp;
    const FriesLayout fl;
    tu.def("fries.count", fp.count, 1.0, 40.0, "薯条根数（按 R 复位后生效）；只用于旧纸盒（box.layout = 0），薯条桶见 bucket_stand、bucket_upper、loose_count");
    tu.def("fries.bucket_stand", fp.bucketStand, 0.0, 40.0, "T024：薯条桶里竖着插几根（默认尺寸下 29 = 插满桶底；多出来的横搭在上面；按 R 复位后生效）");
    tu.def("fries.bucket_upper", fp.bucketUpper, 0.0, 80.0, "T024：薯条桶里第 2 层（站在第 1 层顶上、往外张开成一簇）几根；超过格子数的横搭在上面（按 R 复位后生效）");
    tu.def("fries.fan_deg", fp.fanDeg, 0.0, 40.0, "T024：第 2 层最外圈往外张开的角度（度；越靠里越小，碰到桶壁会自动收回；按 R 复位后生效）");
    tu.def("fries.loose_count", fp.looseCount, 0.0, 30.0, "T024：薯条桶里那一簇上面再杂乱地斜插几根（最容易掉；按 R 复位后生效，box.layout = 0 时不用）");
    tu.def("fries.seed", fp.seed, 0.0, 9999.0, "撒薯条的随机种子（按 R 复位后生效）");
    tu.def("fries.friction", fp.friction, 0.0, 1.5, "薯条的摩擦系数 μ：越大越不容易滑");
    tu.def("fries.restitution", fp.restitution, 0.0, 1.0, "薯条的恢复系数 e：0 = 落下不弹，1 = 弹力球");
    tu.def("fries.rest_threshold", fp.restThreshold, 0.0, 2.0, "接近速度超过它才反弹 m/s");
    tu.def("fries.rolling", fp.rolling, 0.0, 0.01, "滚动阻力臂 m：越大薯条越滚不动");
    tu.def("fries.iterations", fp.iterations, 1.0, 40.0, "序列冲量迭代次数：越大堆得越稳，也越慢");
    tu.def("fries.warm_start", 1.0, 0.0, 1.0, "热启动：1 = 沿用上一步的冲量（堆叠稳），0 = 每步从零解");
    tu.def("fries.sleep_time", fp.sleepTime, 0.1, 5.0, "薯条持续静止这么久就休眠 s");
    tu.def("fries.wake_geff", fp.wakeGeff, 0.05, 5.0, "等效重力变化超过它就叫醒全部薯条 m/s²");
    tu.def("fries.variation", fp.variation, 0.0, 0.9, "每根薯条恢复系数、摩擦的随机差异 ±比例（T012 修订 1；0 = 20 根完全一样，按 R 复位后生效）");
    tu.def("fries.tray_x", fl.trayCenterX, -0.15, 0.15, "纸盒中心的 x m（碗在 x = 0，按 R 复位后生效）");
    tu.def("fries.tray_width", fl.trayWidth, 0.04, 0.15, "纸盒内宽（左右）m（按 R 复位后生效）");
    tu.def("fries.tray_length", fl.trayLength, 0.09, 0.20, "纸盒内长（前后）m，要比薯条长（按 R 复位后生效）");
    tu.def("fries.tray_height", fl.trayHeight, 0.01, 0.12, "纸盒内高 m：越低越容易颠出来（按 R 复位后生效）");
    tu.defColor("fries.color", {0.93, 0.72, 0.30}, "薯条的颜色");
    tu.defColor("fries.tray_color", {0.78, 0.26, 0.20}, "纸盒的颜色");
    // T024 箱内容器（D088、D089、D091）：B 样条薯条桶 + 可乐杯、塑料盒、小盘子，四角各一样，固定不动
    const ContainerParams cp;
    tu.def("box.layout", 1.0, 0.0, 1.0, "箱内布局（T024）：1 = B 样条薯条桶 + 可乐杯、塑料盒、盘子；0 = T023 的方纸盒、没有新容器（旧回放逐字节相同）。按 R 复位后生效");
    tu.def("cont.bucket_x", cp.bucket.cx, -0.2, 0.2, "薯条桶桶底中心的 x m（按 R 复位后生效，容器的参数都是）");
    tu.def("cont.bucket_z", cp.bucket.cz, -0.2, 0.2, "薯条桶桶底中心的 z m（+z 是车尾、靠相机）");
    tu.def("cont.bucket_yaw_deg", cp.bucket.yawDeg, -180.0, 180.0, "薯条桶绕竖轴转多少度：180 = 低口朝相机（默认，人定，D091 修订），0 = 低口朝车头，90 = 朝左");
    tu.def("cont.bucket_bottom_w", cp.bucket.bottomW, 0.03, 0.15, "桶底外沿的宽（左右）m");
    tu.def("cont.bucket_bottom_d", cp.bucket.bottomD, 0.02, 0.12, "桶底外沿的深（前后）m");
    tu.def("cont.bucket_top_w", cp.bucket.topW, 0.03, 0.18, "背面最高处那个高度上的宽 m：比桶底大 = 上宽下窄");
    tu.def("cont.bucket_top_d", cp.bucket.topD, 0.02, 0.14, "背面最高处那个高度上的深 m");
    tu.def("cont.bucket_back_h", cp.bucket.backH, 0.04, 0.2, "背面（最高处）的高 m");
    tu.def("cont.bucket_front_h", cp.bucket.frontH, 0.02, 0.2, "正面低口的高 m：越低薯条越容易颠出来（薯条全长 8 cm）");
    tu.def("cont.bucket_wall_mm", cp.bucket.wall * 1e3, 1.0, 8.0, "桶的纸板厚 mm");
    tu.def("cont.bucket_square_bottom", cp.bucket.squareBottom, 0.3, 1.3, "桶底截面「方」的程度：1 = 圆角矩形，越小越像椭圆");
    tu.def("cont.bucket_square_top", cp.bucket.squareTop, 0.3, 1.3, "桶口截面「方」的程度");
    tu.def("cont.cup_x", cp.cup.cx, -0.2, 0.2, "可乐杯中心的 x m");
    tu.def("cont.cup_z", cp.cup.cz, -0.2, 0.2, "可乐杯中心的 z m");
    tu.def("cont.cup_h", cp.cup.h, 0.05, 0.25, "可乐杯杯身高 m（不含盖子和吸管）");
    tu.def("cont.cup_r0", cp.cup.r0, 0.015, 0.06, "可乐杯杯底半径 m");
    tu.def("cont.cup_r1", cp.cup.r1, 0.015, 0.07, "可乐杯杯口半径 m");
    tu.def("cont.tub_x", cp.tub.cx, -0.2, 0.2, "外卖酸辣粉碗中心的 x m");
    tu.def("cont.tub_z", cp.tub.cz, -0.2, 0.2, "外卖酸辣粉碗中心的 z m");
    tu.def("cont.tub_r0", cp.tub.r0, 0.015, 0.07, "外卖酸辣粉碗的碗底半径 m（上宽下窄）");
    tu.def("cont.tub_r", cp.tub.r, 0.02, 0.08, "外卖酸辣粉碗的碗口半径 m");
    tu.def("cont.tub_h", cp.tub.h, 0.02, 0.15, "外卖酸辣粉碗的碗身高 m（不含盖子）");
    tu.def("cont.plate_x", cp.plate.cx, -0.2, 0.2, "盘子中心的 x m");
    tu.def("cont.plate_z", cp.plate.cz, -0.2, 0.2, "盘子中心的 z m");
    tu.def("cont.plate_r", cp.plate.r, 0.03, 0.09, "盘子半径 m（D089：直径约 12 cm）");
    tu.defColor("cont.cup_color", {0.78, 0.08, 0.09}, "可乐杯杯身的颜色（不印任何标志）");
    tu.defColor("cont.cup_band_color", {0.96, 0.96, 0.95}, "可乐杯杯身中间那道色带的颜色");
    tu.def("cont.cup_band_mm", 18.0, 0.0, 80.0, "可乐杯色带的宽 mm（0 = 没有）");
    tu.defColor("cont.lid_color", {0.93, 0.93, 0.91}, "可乐杯盖子的颜色");
    tu.defColor("cont.straw_color", {0.95, 0.80, 0.18}, "吸管的颜色");
    tu.defColor("cont.tub_color", {0.25, 0.25, 0.27}, "外卖酸辣粉碗身的颜色（深炭灰塑料圆碗）");
    tu.defColor("cont.tub_lid_color", {0.95, 0.95, 0.94}, "外卖酸辣粉碗的白色塑料盖颜色");
    tu.def("cont.plastic_rough", 2.5, 0.0, 6.0, "塑料的粗糙度 = 瓷釉粗糙度贴图 × 它（塑料比瓷釉哑一些）");
    const SpillWarningParams wp;
    tu.def("warn.gap_mm", wp.gapOn * 1e3, 1.0, 30.0, "溢出预警：液面离碗沿小于它（mm）时边框变红。越大越早提醒，也越容易一直亮着");
    tu.def("warn.release_mm", wp.gapRelease * 1e3, 0.0, 15.0, "溢出预警的迟滞 mm：液面要退到「阈值 + 它」以上才解除，避免在阈值附近闪烁");
    tu.def("warn.hold_s", wp.hold, 0.0, 3.0, "溢出预警最短持续时间 s：从最后一次进入危险区算起");
    tu.def("warn.film_mm", 0.8, 0.1, 5.0, "溢出预警：水深小于它（mm）的格子不算汤面，排除汤退下后挂在碗壁上的薄膜");
    tu.def("warn.fade_in_s", wp.fadeIn, 0.005, 1.0, "边框变红的时间常数 s");
    tu.def("warn.fade_out_s", wp.fadeOut, 0.005, 2.0, "边框褪色的时间常数 s");
    tu.def("warn.border_px", 6.0, 1.0, 40.0, "红色边框实色部分的宽度（像素），向内还有一段淡出");
    tu.defColor("warn.color", {0.95, 0.12, 0.10}, "溢出预警边框的颜色");
    const StainParams stp;
    tu.def("stain.sigma_mm", stp.sigma * 1e3, 2.0, 40.0, "湿痕斑点的高斯半径 mm：越大一滴汤摊得越开");
    tu.def("stain.stretch", stp.stretch, 0.0, 10.0, "湿痕沿落地速度方向拉长的程度 s/m：0 = 圆斑");
    tu.def("stain.saturate_mm", 0.4, 0.02, 5.0, "液膜厚度达到它（mm）时箱底湿度约 63%：越小一点点汤就很显眼");
    tu.def("stain.darken", 0.55, 0.1, 1.0, "全湿时箱底颜色乘以它：越小湿痕越暗");
    tu.def("stain.tint", 0.45, 0.0, 1.0, "全湿时混入多少汤的颜色");
    tu.def("stain.wet_rough", 0.12, 0.045, 1.0, "全湿时箱底的粗糙度（T019，PBR）：越小水光越锐、越亮（取代 T008 的 gloss、shininess）");
    // T025 B：箱底的汤会流（虚拟管道浅水 + 层流底摩擦 + 接触角滞后，D093）
    const FloorFilmParams ffp;
    const FloorReliefParams rp;
    tu.def("stain.shade", 1.0, 0.0, 1.0, "1 = 湿痕画成盖在铝箔上的一层透明的汤（T025 A：液面反光、按厚度吸收染色、边缘清楚）；0 = T008–T023 的变暗 + 变光滑（对比用）");
    tu.def("stain.film_rough", 0.06, 0.045, 0.6, "T025 A：液面的粗糙度：越小倒影越清楚、高光越尖");
    tu.def("stain.edge_mm", 0.03, 0.005, 0.5, "T025 A：接触线：液膜厚度过了它才算盖上一层汤（mm）；越大湿痕边缘越往里缩");
    tu.def("stain.film_flatten", 0.7, 0.0, 1.0, "T025 A：汤填平铝箔褶皱的程度：积水里看到的铝箔更平、闪点更少（0 = 和干的一样皱）");
    tu.def("stain.residue", 0.5, 0.0, 1.0, "T025 A：只剩一层薄膜的地方留多少汤色（汤里的油和汤料）：0 = 薄膜几乎完全透明，只看得到反光");
    tu.def("stain.flow", 1.0, 0.0, 1.0, "1 = 箱底的汤在等效重力下流动（T025）；0 = 落在哪就留在哪（T022a，旧回放的 stain.* 逐字节相同）");
    tu.def("stain.flow_grid", 96.0, 32.0, 256.0, "箱底液膜网格每边几格（按 R 生效）：96 约 4 mm 一格；128 更细，但大片积水流动时每步约 0.6 ms（96 约 0.26 ms）");
    tu.def("stain.viscosity", ffp.nu * 1e6, 0.5, 50.0, "汤的运动粘度 mm²/s（水 1，清汤 1.5–3）：越大流得越慢、流过的地方留的膜越厚");
    tu.def("stain.pin_mm", ffp.hPin * 1e3, 0.01, 1.0, "后退门槛 mm：汤流走后原地至少留这么厚的一层（湿痕不会消失）");
    tu.def("stain.advance_mm", ffp.hAdv * 1e3, 0.1, 6.0, "前进门槛 mm：往干的地方爬，前沿要攒到这么厚。一摊汤停下时平均约它的一半厚：越大一摊越小越厚");
    tu.def("stain.relief_mm", rp.rms * 1e3, 0.0, 5.0, "箱底起伏（软袋底凹凸不平）的均方根 mm，按 R 生效；0 = 平地");
    tu.def("stain.relief_cm", rp.scale * 100.0, 1.0, 20.0, "箱底起伏的尺度 cm（一个鼓包大概多宽），按 R 生效");
    tu.def("stain.relief_sag_mm", rp.sag * 1e3, -5.0, 5.0, "箱底中间比四角低多少 mm（正 = 中间下凹，汤往中间流），按 R 生效");
    tu.def("stain.pin_var", rp.pinVar, 0.0, 1.5, "表面不均匀：各处前进门槛的相对起伏（0 = 处处一样，边缘会沿网格方向变方；越大边缘越弯曲），按 R 生效");
    tu.def("stain.pin_cm", rp.pinScale * 100.0, 0.3, 5.0, "表面不均匀的尺度 cm，按 R 生效");
    // T022 飞溅粒子：汤从碗沿洒出去时是大小不一的液团（D085），在等效重力下飞出去，落到箱底摊开成湿痕（D084）、溅起小液滴
    const SplashParams sh;
    tu.def("splash.aplus", 1.0, 0.0, 1.0, "A+ 连续出流与弱邻域相互作用；0 保留 D085/D086 旧模拟（切换后 R 重置）");
    tu.def("splash.aplus_capacity", 6000.0, 64.0, 12000.0, "A+ 粒子容量，独立于旧模式上限");
    tu.def("splash.particle_ml", sh.particleVolume * 1e6, 0.005, 0.2, "A+ 每个采样最大目标体积 mL，小事件保留实际体积");
    tu.def("splash.neighbor_mm", sh.neighborRadius * 1e3, 3.0, 20.0, "A+ 邻域半径 mm");
    tu.def("splash.cohesion", sh.cohesion, 0.0, 8.0, "A+ 弱内聚加速度 m/s²；0 关闭内聚");
    tu.def("splash.repulsion", sh.repulsion, 0.0, 40.0, "A+ 短程排斥加速度 m/s²，防止聚成一个点");
    tu.def("splash.xsph_rate", sh.xsphRate, 0.0, 30.0, "A+ 速度平滑率 s⁻¹；0 关闭速度平滑");
    tu.def("splash.neighbor_dv", sh.maxNeighborDv, 0.0, 0.2, "A+ 每个点每 1/120 秒邻域修正的总和上限 m/s（逐对限制，每对仍守恒动量；挤得太近的点不会把别的点一起压住）");
    tu.def("splash.aplus_up_ms", sh.sourceUp, 0.0, 0.5, "A+ 采样点越过碗沿时向上的初速 m/s：越大弧线越高");
    tu.def("splash.aplus_jitter", sh.sourceJitter, 0.0, 0.5, "A+ 采样点出射速度的随机扰动（相对流速）：径向、切向、向上各 ±它；0 = 完全规整（会排成弧带）");
    tu.def("splash.aplus_crown_spread", sh.crownSpread, 0.0, 3.0, "A+ 溅起的小液滴往四周散开的水平速度 = 弹起速度 × 它：越大溅得越开");
    tu.def("splash.aplus_crown_up", sh.crownUp, 0.0, 1.5, "A+ 溅起的小液滴的竖直速度 = 弹起速度 × 它：越小越贴地（1 = 旧模式，竖直的一根根）");
    tu.def("splash.ssfr", 1.0, 0.0, 1.0, "高度场和飞溅共用屏幕空间液体材质；0 回到旧着色");
    tu.def("splash.ssfr_radius", 1.5, 1.0, 2.5, "SSFR 球核放大倍数，光学厚度按体积归一");
    tu.def("splash.ssfr_iterations", 2.0, 0.0, 4.0, "窄深度范围滤波次数，0 显示原始粒子球面");
    tu.def("splash.ssfr_filter_mm", 3.0, 0.5, 8.0, "SSFR 世界空间滤波半径 mm");
    tu.def("splash.ssfr_scatter", 0.35, 0.0, 1.0, "SSFR 汤自身颜色的强度：被汤吸收掉的那部分光，有多少按汤的颜色散射回来（0 = 只剩透过去的背景和反光）");
    tu.def("splash.ssfr_refract", 0.7, 0.0, 3.0, "SSFR 折射偏移 = 厚度 × 它（屏幕空间近似）：越大透过汤看到的碗底越歪");
    tu.def("splash.ssfr_refract_max_mm", 12.0, 0.0, 40.0, "SSFR 折射偏移的上限 mm（厚的地方不至于歪得离谱）");
    tu.def("splash.enabled", 1.0, 0.0, 1.0, "飞溅粒子（T022）：1 = 洒出的汤变成液滴飞出去；0 = 和 T008 一样直接按平抛落点画湿痕（旧回放逐字节相同）");
    tu.def("splash.stain_from_drops", 1.0, 0.0, 1.0, "1 = 湿痕由液滴落地时画（D084，落点、时刻和液滴一致）；0 = 湿痕照 T008 直接算，液滴只是画面（对比用）");
    tu.def("splash.blob_min_ml", sh.blobMin * 1e6, 0.01, 5.0, "液团（D085）最小多大 mL：每团在 blob_min_ml 和 blob_max_ml 之间按对数均匀随机（小团多、大团少）");
    tu.def("splash.blob_max_ml", sh.blobMax * 1e6, 0.01, 10.0, "液团最大多大 mL（2 mL 约 7.8 mm 半径）。两个都调小 = 更碎、更多团");
    tu.def("splash.max_per_event", sh.maxPerEvent, 1.0, 64.0, "碗沿分成 32 个扇区，每个扇区一步（1/120 s）最多出几团：洒得猛时最后一团把这一步的汤全带走");
    tu.def("splash.max_particles", sh.maxParticles, 16.0, 4000.0, "同时最多多少颗（液团 + 溅起的液滴）；满了以后新洒的汤按 T008 的平抛落点直接画湿痕（体积不丢）");
    tu.def("splash.jitter", sh.jitter, 0.0, 1.0, "液团出射速度的随机扰动（相对流速的比例）：0 = 每团一模一样，越大越散");
    tu.def("splash.up_speed", sh.upSpeed, 0.0, 1.0, "液团越过碗沿时向上的初速 m/s（每团随机取 0.5–1 倍）：越大弧线越高");
    tu.def("splash.pos_jitter_mm", sh.posJitter * 1e3, 0.0, 20.0, "液团出发点沿碗沿的随机错开 mm（默认约半个扇区）");
    tu.def("splash.crown_speed", sh.crownSpeed, 0.0, 5.0, "液团落地时竖直速度超过它（m/s）才溅起小液滴。从碗沿自由落到箱底约 1.1 m/s");
    tu.def("splash.crown_drop_ml", sh.crownDrop * 1e6, 0.002, 0.5, "落地溅起的小液滴平均多大 mL（0.02 mL 约 1.7 mm 半径）：颗数 = crown_fraction × 团的体积 ÷ 它");
    tu.def("splash.crown_max", sh.crownMax, 0.0, 30.0, "一团落地最多溅起几颗（0 = 不溅）");
    tu.def("splash.surface_tension", sh.surfaceTension, 0.02, 0.08, "汤的表面张力 N/m（水 0.072）：越小液团落地摊得越开（湿痕越大），画面上液团晃得越慢");
    tu.def("splash.crown_fraction", sh.crownFraction, 0.0, 0.8, "溅起的小液滴一共分走这一团多少体积（颗数也跟着团的体积走）");
    tu.def("splash.crown_restitution", sh.crownRestitution, 0.0, 1.0, "溅起的速度 = 落地竖直速度 × 它：越大溅得越高越远");
    tu.def("splash.radius_scale", 1.0, 0.2, 4.0, "画面上液团、液滴的半径 = 体积等效球的半径 × 它（只影响画面）");
    tu.def("splash.stretch_s", 0.012, 0.0, 0.1, "液团、液滴沿速度方向再拉长（运动模糊）：多出 |v| × 它的长度（s，只影响画面）。0 = 圆点");
    tu.def("splash.roughness", 0.15, 0.045, 1.0, "液团、液滴的粗糙度（PBR）：越小高光越小越亮，像水珠");
    tu.def("splash.blob_elong", 0.8, 0.0, 4.0, "液团刚离开碗沿时沿速度方向被拉长多少（长短轴比 = 1 + 它），之后靠表面张力变圆（只影响画面）");
    tu.def("splash.blob_wobble", 0.18, 0.0, 0.5, "液团轮廓的起伏幅度（相对半径）：0 = 光滑椭球，越大越不规则（只影响画面）");
    tu.def("splash.sheet", 1.0, 0.0, 1.0, "液膜（D086）：1 = 碗沿翻出去的汤是一张连着的膜（像浪头），拉开就撕、撕处甩出小液滴；0 = 一团团的液团（D085）");
    tu.def("splash.sheet_jitter", sh.sheetJitter, 0.0, 0.5, "膜上各点出射速度的随机扰动（相对流速）：越大膜越皱、越早撕开");
    tu.def("splash.sheet_tear", sh.sheetTear, 1.5, 30.0, "膜上一小格的面积比刚出碗沿时大了这么多倍（变薄到 1/它）就破，撕开拉得最长的那条线：越小越早裂成一条条，越大越像一整张");
    tu.def("splash.fringe_fraction", sh.fringeFraction, 0.0, 0.5, "撕开一处时，两端各拿出多少体积甩成小液滴（浪花边上的碎沫）");
    tu.def("splash.fringe_count", sh.fringeCount, 0.0, 6.0, "撕开一处甩出几颗小液滴");
    // ---- T026：煎饺（盘子上，和薯条同一个求解器）、有盖的可乐和酸辣粉。只有一局三单（delivery 场景）的清单里有它们 ----
    tu.def("dumpling.count", 10.0, 1.0, 16.0, "盘子上几个煎饺（底层 2×3 + 上层 2×2 交错叠放；开单时生效）");
    tu.def("dumpling.radius_mm", 7.0, 4.0, 15.0, "煎饺碰撞胶囊的半径 mm（画面上压扁、加宽一点，底面和碰撞对齐）");
    tu.def("dumpling.half_len_mm", 9.0, 2.0, 25.0, "煎饺胶囊中段的半长 mm：总长 = 2 ×（半长 + 半径）");
    tu.def("dumpling.mass_g", 15.0, 2.0, 60.0, "每个煎饺的质量 g");
    tu.def("dumpling.friction", 0.7, 0.0, 1.5, "煎饺的摩擦系数（油煎的底比薯条黏一点）");
    tu.def("dumpling.restitution", 0.05, 0.0, 1.0, "煎饺的恢复系数（软，几乎不弹）");
    tu.def("dumpling.seed", 11.0, 0.0, 1000.0, "摆煎饺的随机种子");
    tu.defColor("dumpling.color", {0.96, 0.89, 0.70}, "煎饺面皮的颜色");
    tu.defColor("dumpling.sear_color", {0.68, 0.36, 0.11}, "煎饺底部煎焦的金棕色");
    tu.def("dumpling.width", 1.35, 1.0, 2.0, "画面上煎饺横向加宽的倍数（只影响画面）");
    tu.def("dumpling.flat", 0.75, 0.4, 1.0, "画面上煎饺竖向压扁的倍数（只影响画面；底面对齐碰撞胶囊的底）");
    tu.def("sealed.cola_fill", 0.9, 0.3, 1.0, "可乐开局液深 = 杯高 × 它（越满越容易从吸管孔漏）");
    tu.def("sealed.cola_hole_mm2", 6.0, 0.0, 50.0, "吸管孔和吸管之间的缝的有效面积 mm²（0 = 不漏）");
    tu.def("sealed.tub_fill", 0.72, 0.3, 1.0, "酸辣粉开局液深 = 碗高 × 它");
    tu.def("sealed.tub_threshold_mm", 15.0, 0.0, 50.0, "酸辣粉塑料盖卡扣密封门槛 mm：液面超过碗口这么多才顶开盖缝漏液（轻微颠簸不漏）");
    tu.def("sealed.tub_gap_mm2", 15.0, 0.0, 100.0, "外卖碗盖缝的有效面积 mm²（盖子边一整圈，液面最高的那一点漏；0 = 不漏）");
    tu.def("sealed.cd", 0.6, 0.1, 1.0, "小孔出流的流量系数 C_d（Torricelli：Q = C_d·A·√(2|g|Δh)）");
    tu.def("sealed.damping", 0.08, 0.0, 1.0, "有盖液体晃动的阻尼比 ζ（一阶晃动模态）");
    // ---- T027：结算开箱时的箱内视角与光照 ----
    tu.def("settle.box_pitch", 62.0, 20.0, 88.0, "开箱俯角下限（度），实际俯角还取决于骑手眼位");
    tu.def("settle.box_dist", 0.98, 0.45, 1.8, "开箱观察距离 m，过近时按箱体尺寸自动拉远");
    tu.def("settle.box_fov", 31.0, 15.0, 60.0, "开箱垂直视角下限（度），自动扩大到能容纳箱口和箱底");
    tu.def("settle.box_shift_x", 0.095, -0.25, 0.25, "开箱观察目标横向偏移 m（正值沿车尾方向）");
    tu.def("settle.orbit_deg_s", 0.0, -45.0, 45.0, "结算放大后箱子相机绕竖轴慢转的速度（度/秒，默认 0 不转）");
    tu.def("settle.light_closed", 0.18, 0.02, 1.0, "盖板显现一瞬间的箱内亮度倍数");
    tu.def("settle.light_open", 1.35, 0.8, 2.5, "结算箱盖全开时箱内展示光的亮度倍数");
}

BoxScene::~BoxScene() {
    if (m_emptyVao) glDeleteVertexArrays(1, &m_emptyVao);
    if (m_splashSteps > 0 && m_splash.spawned() > 0)
        std::fprintf(stderr, "[INFO] 飞溅粒子统计：从碗沿共出 %lld 个（液团、液膜上的点或 A+ 采样点）、%lld 颗溅起的液滴，液膜撕开 %lld 处，同时最多 %d 颗；模拟平均 %.1f µs/步、最慢 %.1f µs\n",
                     m_splash.blobsSpawned(), m_splash.spawned() - m_splash.blobsSpawned(), m_splash.tears(), m_splash.peakAlive(), m_splashUs / static_cast<double>(m_splashSteps),
                     m_splashUsMax);
    if (m_filmSteps > 0)
        std::fprintf(stderr, "[INFO] 箱底液膜统计：%d² 格，湿面积 %.1f cm²，体积 %.2f mL；模拟平均 %.1f µs/步、最慢 %.1f µs（%lld 步，平均每步 %.2f 个小步）\n",
                     m_film.size(), m_film.wetArea() * 1e4, m_film.volume() * 1e6, m_filmUs / static_cast<double>(m_filmSteps),
                     m_filmUsMax, m_filmSteps, static_cast<double>(m_filmSubsteps) / static_cast<double>(m_filmSteps));
}

BoxGeometry BoxScene::readGeometry() {
    const auto& tu = core::Tuning::instance();
    BoxGeometry g;
    g.innerWidth = static_cast<float>(tu.f("box.inner_width"));
    g.innerHeight = static_cast<float>(tu.f("box.inner_height"));
    g.bowlRadius = static_cast<float>(tu.f("bowl.radius"));
    g.bowlDepth = static_cast<float>(tu.f("bowl.depth"));
    g.bowlThickness = static_cast<float>(tu.f("bowl.thickness"));
    return g;
}

BowlShape BoxScene::readBowlShape() {
    const auto& tu = core::Tuning::instance();
    BowlShape b;
    b.radius = tu.f("bowl.radius");
    b.depth = tu.f("bowl.depth");
    return b;
}

SoupParams BoxScene::readSoupParams() {
    const auto& tu = core::Tuning::instance();
    SoupParams p;
    p.fill = tu.f("soup.fill");
    p.freqScale = tu.f("soup.freq_scale");
    p.damping = tu.f("soup.damping");
    p.spillCoeff = tu.f("soup.spill_coeff");
    p.viscosity = tu.f("soup.viscosity") * 1e-6;  // mm²/s → m²/s
    p.smoothing = tu.f("soup.smoothing") * 1e-6;
    return p;
}

FriesParams BoxScene::readFriesParams() {
    const auto& tu = core::Tuning::instance();
    FriesParams p;
    p.count = static_cast<int>(std::lround(tu.f("fries.count")));
    p.bucketStand = static_cast<int>(std::lround(tu.f("fries.bucket_stand")));
    p.bucketUpper = static_cast<int>(std::lround(tu.f("fries.bucket_upper")));
    p.fanDeg = tu.f("fries.fan_deg");
    p.looseCount = static_cast<int>(std::lround(tu.f("fries.loose_count")));
    p.seed = static_cast<int>(std::lround(tu.f("fries.seed")));
    p.friction = tu.f("fries.friction");
    p.restitution = tu.f("fries.restitution");
    p.restThreshold = tu.f("fries.rest_threshold");
    p.rolling = tu.f("fries.rolling");
    p.iterations = static_cast<int>(std::lround(tu.f("fries.iterations")));
    p.warmStart = tu.f("fries.warm_start") >= 0.5;
    p.sleepTime = tu.f("fries.sleep_time");
    p.wakeGeff = tu.f("fries.wake_geff");
    p.variation = tu.f("fries.variation");
    return p;
}

FriesLayout BoxScene::readFriesLayout() {
    const auto& tu = core::Tuning::instance();
    const BoxGeometry g = readGeometry();
    FriesLayout l;
    l.boxHalfWidth = 0.5 * g.innerWidth;
    l.floorY = g.floorY();
    l.ceilingY = 0.5 * g.innerHeight;
    l.bowlRadius = g.bowlRadius + g.bowlThickness;
    l.bowlTopY = g.bowlBottomY() + g.bowlDepth;
    l.trayCenterX = tu.f("fries.tray_x");
    l.trayWidth = tu.f("fries.tray_width");
    l.trayLength = tu.f("fries.tray_length");
    l.trayHeight = tu.f("fries.tray_height");
    if (tu.f("box.layout") > 0.5) {  // T024：薯条桶 + 三个容器
        const ContainerParams cp = readContainerParams();
        l.bucket = std::make_shared<const FryBucket>(cp.bucket);
        l.extraSolids = cp.solids();
    }
    return l;
}

ContainerParams BoxScene::readContainerParams() {
    const auto& tu = core::Tuning::instance();
    ContainerParams c;
    c.floorY = readGeometry().floorY();
    BucketParams& b = c.bucket;
    b.floorY = c.floorY;
    b.cx = tu.f("cont.bucket_x");
    b.cz = tu.f("cont.bucket_z");
    b.yawDeg = tu.f("cont.bucket_yaw_deg");
    b.bottomW = tu.f("cont.bucket_bottom_w");
    b.bottomD = tu.f("cont.bucket_bottom_d");
    b.topW = tu.f("cont.bucket_top_w");
    b.topD = tu.f("cont.bucket_top_d");
    b.backH = tu.f("cont.bucket_back_h");
    b.frontH = std::min(tu.f("cont.bucket_front_h"), b.backH);
    b.wall = tu.f("cont.bucket_wall_mm") * 1e-3;
    b.squareBottom = tu.f("cont.bucket_square_bottom");
    b.squareTop = tu.f("cont.bucket_square_top");
    c.cup.cx = tu.f("cont.cup_x");
    c.cup.cz = tu.f("cont.cup_z");
    c.cup.h = tu.f("cont.cup_h");
    c.cup.r0 = tu.f("cont.cup_r0");
    c.cup.r1 = tu.f("cont.cup_r1");
    c.tub.cx = tu.f("cont.tub_x");
    c.tub.cz = tu.f("cont.tub_z");
    c.tub.r0 = tu.f("cont.tub_r0");
    c.tub.r = tu.f("cont.tub_r");
    c.tub.h = tu.f("cont.tub_h");
    c.plate.cx = tu.f("cont.plate_x");
    c.plate.cz = tu.f("cont.plate_z");
    c.plate.r = tu.f("cont.plate_r");
    c.plate.footR = 2.0 / 3.0 * c.plate.r;  // 圈足是盘子的 2/3（默认 4 cm / 6 cm）
    return c;
}

FloorFilmParams BoxScene::readFilmParams() {
    const auto& tu = core::Tuning::instance();
    FloorFilmParams p;
    p.nu = tu.f("stain.viscosity") * 1e-6;  // mm²/s → m²/s
    p.hPin = tu.f("stain.pin_mm") * 1e-3;
    p.hAdv = tu.f("stain.advance_mm") * 1e-3;
    return p;
}

FloorReliefParams BoxScene::readReliefParams() {
    const auto& tu = core::Tuning::instance();
    FloorReliefParams r;
    r.rms = tu.f("stain.relief_mm") * 1e-3;
    r.scale = tu.f("stain.relief_cm") * 1e-2;
    r.sag = tu.f("stain.relief_sag_mm") * 1e-3;
    r.pinVar = tu.f("stain.pin_var");
    r.pinScale = tu.f("stain.pin_cm") * 1e-2;
    return r;
}

bool BoxScene::flowOn() { return core::Tuning::instance().f("stain.flow") > 0.5; }

StainParams BoxScene::readStainParams() {
    const auto& tu = core::Tuning::instance();
    StainParams p;
    p.sigma = tu.f("stain.sigma_mm") * 1e-3;
    p.stretch = tu.f("stain.stretch");
    return p;
}

SplashParams BoxScene::readSplashParams() {
    const auto& tu = core::Tuning::instance();
    SplashParams p;
    p.blobMin = tu.f("splash.blob_min_ml") * 1e-6;  // mL → m³
    p.blobMax = tu.f("splash.blob_max_ml") * 1e-6;
    p.maxPerEvent = static_cast<int>(std::lround(tu.f("splash.max_per_event")));
    p.maxParticles = static_cast<int>(std::lround(tu.f("splash.max_particles")));
    p.jitter = tu.f("splash.jitter");
    p.upSpeed = tu.f("splash.up_speed");
    p.posJitter = tu.f("splash.pos_jitter_mm") * 1e-3;
    p.crownSpeed = tu.f("splash.crown_speed");
    p.crownDrop = tu.f("splash.crown_drop_ml") * 1e-6;
    p.crownMax = static_cast<int>(std::lround(tu.f("splash.crown_max")));
    p.surfaceTension = tu.f("splash.surface_tension");
    p.sheet = tu.f("splash.sheet") > 0.5;
    p.sheetJitter = tu.f("splash.sheet_jitter");
    p.sheetTear = tu.f("splash.sheet_tear");
    p.fringeFraction = tu.f("splash.fringe_fraction");
    p.fringeCount = static_cast<int>(std::lround(tu.f("splash.fringe_count")));
    p.crownFraction = tu.f("splash.crown_fraction");
    p.crownRestitution = tu.f("splash.crown_restitution");
    p.continuous = tu.f("splash.aplus") > 0.5;
    if (p.continuous) {
        p.sheet = false;
        p.maxParticles = static_cast<int>(std::lround(tu.f("splash.aplus_capacity")));
        p.particleVolume = tu.f("splash.particle_ml") * 1e-6;
        p.neighborRadius = tu.f("splash.neighbor_mm") * 1e-3;
        p.cohesion = tu.f("splash.cohesion"); p.repulsion = tu.f("splash.repulsion");
        p.xsphRate = tu.f("splash.xsph_rate"); p.maxNeighborDv = tu.f("splash.neighbor_dv");
        p.sourceUp = tu.f("splash.aplus_up_ms"); p.sourceJitter = tu.f("splash.aplus_jitter");
        p.crownSpread = tu.f("splash.aplus_crown_spread"); p.crownUp = tu.f("splash.aplus_crown_up");
    }
    return p;
}

// ============================ T026：一局三单的箱子 ============================

FriesParams BoxScene::readDumplingParams() {
    const auto& tu = core::Tuning::instance();
    FriesParams p = readFriesParams();  // 求解器的迭代、休眠等和薯条一样
    p.count = static_cast<int>(std::lround(tu.f("dumpling.count")));
    p.radius = tu.f("dumpling.radius_mm") * 1e-3;
    p.halfLength = tu.f("dumpling.half_len_mm") * 1e-3;
    p.mass = tu.f("dumpling.mass_g") * 1e-3;
    p.friction = tu.f("dumpling.friction");
    p.restitution = tu.f("dumpling.restitution");
    p.seed = static_cast<int>(std::lround(tu.f("dumpling.seed")));
    p.variation = 0.0;
    return p;
}

// 可乐杯：上宽下窄的锥台，液体当半径取平均的圆柱；盖子就在杯口（拱顶里的空间不算）；吸管在杯心 +x 方向 strawOffset 处
SealedLiquidParams BoxScene::readColaParams(const ContainerParams& c) {
    const auto& tu = core::Tuning::instance();
    SealedLiquidParams p;
    p.radius = 0.5 * (c.cup.r0 + c.cup.r1);
    p.lidY = c.cup.h;
    p.fill = tu.f("sealed.cola_fill");
    p.rimGap = false;
    p.hole = {c.cup.strawOffset, 0.0};
    p.holeArea = tu.f("sealed.cola_hole_mm2") * 1e-6;
    p.cd = tu.f("sealed.cd");
    p.damping = tu.f("sealed.damping");
    return p;
}

// 外卖酸辣粉圆碗：上宽下窄的锥台，等效半径取平均，白色塑料盖有卡扣密封门槛（crackHead），猛颠才从盖缝漏出
SealedLiquidParams BoxScene::readTubParams(const ContainerParams& c) {
    const auto& tu = core::Tuning::instance();
    SealedLiquidParams p;
    p.radius = 0.5 * (c.tub.r0 + c.tub.r);
    p.lidY = c.tub.h;
    p.fill = tu.f("sealed.tub_fill");
    p.rimGap = true;
    p.holeArea = tu.f("sealed.tub_gap_mm2") * 1e-6;
    p.crackHead = tu.f("sealed.tub_threshold_mm") * 1e-3;
    p.cd = tu.f("sealed.cd");
    p.damping = tu.f("sealed.damping");
    return p;
}

// 碰撞体按「还在箱子里的容器」建：旧清单（m_containers = 全部）时和 readFriesLayout() 完全一样
FriesLayout BoxScene::layoutFor(bool dumplings) const {
    FriesLayout l = readFriesLayout();
    if (m_containers == kFoodAll && !dumplings) return l;
    if (!(m_containers & kFoodSoup)) l.hasBowl = false;
    if (l.bucket) {  // box.layout = 1：容器用开单时定下来的那组参数
        l.bucket = std::make_shared<const FryBucket>(m_cont.bucket);
        l.extraSolids = m_cont.solids();  // [0] 可乐杯 [1] 塑料盒 [2] 盘子
        std::vector<Frustum> keep;
        if (m_containers & kFoodCola) keep.push_back(l.extraSolids[0]);
        if (m_containers & kFoodTub) keep.push_back(l.extraSolids[1]);
        // 薯条碰的盘子仍是实心锥台（和 T024 一样）；煎饺碰的是盘子的真实剖面（下面的 plate）
        if ((m_containers & kFoodDumpling) && !dumplings) keep.push_back(l.extraSolids[2]);
        l.extraSolids = std::move(keep);
    }
    if (!(m_containers & kFoodFries)) {
        l.bucket.reset();
        l.noTray = true;
    }
    if (dumplings && (m_containers & kFoodDumpling)) {
        const PlateParams& pp = m_cont.plate;
        l.plate.on = true;
        l.plate.cx = pp.cx;
        l.plate.cz = pp.cz;
        l.plate.r = pp.r;
        l.plate.floorY = m_cont.floorY;
        l.plate.topY = m_cont.floorY + plateWellY(pp);
        l.plate.inner = pp.r - 0.004;  // 盘沿顶的内缘（plateSection 的第 4 个点）
        l.plate.section = plateSection(pp);
    }
    return l;
}

// 箱底液膜里挡住的格子：碗脚（按碗口外沿半径，和 T008 落点一样）+ 薯条桶、还在的容器、旧纸盒在箱底的占地
std::function<bool(double, double)> BoxScene::filmSolid() const {
    const BoxGeometry g = readGeometry();
    const FriesLayout lay = m_fries.layout();
    const std::vector<FriesAabb> tray = friesTrayPieces(lay);
    const double keepOut = (m_containers & kFoodSoup) ? static_cast<double>(g.bowlRadius) + g.bowlThickness : 0.0;
    const double y = static_cast<double>(g.floorY()) + 1e-3;  // 箱底往上 1 mm 那一层的截面
    return [lay, tray, keepOut, y](double x, double z) {
        if (x * x + z * z < keepOut * keepOut) return true;
        const glm::dvec3 p(x, y, z);
        glm::dvec3 n;
        if (lay.bucket && lay.bucket->outerDistance(p, n) < 0.0) return true;
        for (const Frustum& f : lay.extraSolids)
            if (f.contains(p)) return true;
        for (const FriesAabb& a : tray)
            if (a.min.y <= y && x >= a.min.x && x <= a.max.x && z >= a.min.z && z <= a.max.z) return true;
        return false;
    };
}

double BoxScene::liveFraction(int bit) const {
    switch (bit) {
        case kFoodFries: return m_fries.fraction();
        case kFoodSoup: return soupFraction();
        case kFoodCola: return m_cola.fraction();
        case kFoodDumpling: return m_dumplings.fraction();
        case kFoodTub: return m_tubLiquid.fraction();
        default: return 1.0;
    }
}

double BoxScene::itemFraction(int bit) const {
    if (m_items & bit) return liveFraction(bit);
    return m_removedFraction[static_cast<size_t>(std::countr_zero(static_cast<unsigned>(bit)))];
}

double BoxScene::leakedVolume() const { return m_cola.leaked() + m_tubLiquid.leaked(); }

void BoxScene::removeItems(int mask) {
    mask &= m_items;
    if (mask == 0) return;
    for (int b = 0; b < 5; ++b)
        if (mask & (1 << b)) m_removedFraction[static_cast<size_t>(b)] = liveFraction(1 << b);
    // 先按旧的容器判断「在容器里」，拿走这些；再换碰撞体
    if (mask & kFoodFries) m_fries.removeHeld();
    if (mask & kFoodDumpling) m_dumplings.removeHeld();
    m_items &= ~mask;
    m_containers &= ~mask;
    m_fries.setLayout(layoutFor(false));
    if (!m_dumplings.bodies().empty()) m_dumplings.setLayout(layoutFor(true));
    if (flowOn() && !m_film.empty()) m_film.setSolid(filmSolid());
    if (mask & kFoodSoup) m_warning.reset();
}

struct BoxScene::Snapshot {
    BoxInput in;
    glm::vec3 geffPrev{0.0f}, geffCurr{0.0f};
    Soup soup;
    Soup::State soupPrev;
    SoupSwe swe;
    std::vector<double> swePrev;
    int sweGridN = 0;
    Fries fries, dumplings;
    SealedLiquid cola, tub;
    Stain stain;
    FloorFilm film;
    SpillWarning warning;
    Splash splash;
    int menu = kFoodLegacy, items = kFoodLegacy, containers = kFoodAll;
    std::array<double, 5> removed{};
    ContainerParams cont;
};

std::shared_ptr<const BoxScene::Snapshot> BoxScene::snapshot() const {
    auto s = std::make_shared<Snapshot>();
    s->in = m_in;
    s->geffPrev = m_geffPrev;
    s->geffCurr = m_geffCurr;
    s->soup = m_soup;
    s->soupPrev = m_soupPrev;
    s->swe = m_swe;
    s->swePrev = m_swePrev;
    s->sweGridN = m_sweGridN;
    s->fries = m_fries;
    s->dumplings = m_dumplings;
    s->cola = m_cola;
    s->tub = m_tubLiquid;
    s->stain = m_stain;
    s->film = m_film;
    s->warning = m_warning;
    s->splash = m_splash;
    s->menu = m_menu;
    s->items = m_items;
    s->containers = m_containers;
    s->removed = m_removedFraction;
    s->cont = m_cont;
    return s;
}

void BoxScene::restore(const Snapshot& s) {
    m_in = s.in;
    m_geffPrev = s.geffPrev;
    m_geffCurr = s.geffCurr;
    m_soup = s.soup;
    m_soupPrev = s.soupPrev;
    m_swe = s.swe;
    m_swePrev = s.swePrev;
    m_sweGridN = s.sweGridN;
    m_fries = s.fries;
    m_dumplings = s.dumplings;
    m_cola = s.cola;
    m_tubLiquid = s.tub;
    m_stain.restoreFrom(s.stain);  // 湿痕纹理在显卡上累加：代数加一、重画快照之前的斑点
    m_film.restoreFrom(s.film);    // 版本号继续往上加，渲染端重新上传
    m_warning = s.warning;
    m_splash = s.splash;
    m_menu = s.menu;
    m_items = s.items;
    m_containers = s.containers;
    m_removedFraction = s.removed;
    m_cont = s.cont;
}

SplashWorld BoxScene::splashWorld() const {
    const BoxGeometry g = readGeometry();
    SplashWorld w;
    w.halfWidth = 0.5 * g.innerWidth;
    w.floorY = g.floorY();
    w.topY = 0.5 * g.innerHeight;
    w.rimTopY = static_cast<double>(g.bowlBottomY()) + g.bowlDepth;  // 碗沿顶面（和 T008 的落差一致：碗深 + 壁厚）
    w.lipRadius = static_cast<double>(g.bowlRadius) + g.bowlThickness;
    if (!(m_containers & kFoodSoup)) w.lipRadius = 0.0;  // T026：碗被拿走了，液滴不再被碗外壁挡住
    // T024：薯条桶和三个容器（旧布局时 bucket 为空、solids 为空，液滴的算法和以前完全一样）
    w.bucket = m_fries.layout().bucket.get();
    w.solids = m_fries.layout().extraSolids;
    // 纸盒：5 块板的外包围盒（掉进去的液滴算落进纸盒）
    const std::vector<FriesAabb> pieces = friesTrayPieces(m_fries.layout());
    w.hasTray = !pieces.empty();
    if (w.hasTray) {
        w.trayMin = pieces[0].min;
        w.trayMax = pieces[0].max;
        for (const FriesAabb& a : pieces) {
            w.trayMin = glm::min(w.trayMin, a.min);
            w.trayMax = glm::max(w.trayMax, a.max);
        }
    }
    return w;
}

SpillWarningParams BoxScene::readWarningParams() {
    const auto& tu = core::Tuning::instance();
    SpillWarningParams p;
    p.gapOn = tu.f("warn.gap_mm") * 1e-3;
    p.gapRelease = tu.f("warn.release_mm") * 1e-3;
    p.hold = tu.f("warn.hold_s");
    p.fadeIn = tu.f("warn.fade_in_s");
    p.fadeOut = tu.f("warn.fade_out_s");
    return p;
}

bool BoxScene::useShallowWater() { return core::Tuning::instance().f("soup.model") >= 0.5; }

void BoxScene::resetStain() {
    const BoxGeometry g = readGeometry();
    // 汤从碗沿（碗内壁最低点之上 D）落到箱底（碗内壁最低点之下一个壁厚）
    m_stain.reset(0.5 * g.innerWidth, g.bowlRadius + g.bowlThickness, g.bowlDepth + g.bowlThickness);
    m_splash.reset();  // T022：空中的液滴跟着湿痕一起清掉（R 重来、面板里改了箱子尺寸）
    resetFilm();
}

// T025：箱底液膜网格。挡住的格子 = 碗脚（和 T008 落点一样按碗口外沿半径）+ 薯条桶、三个容器、旧纸盒在箱底的占地
void BoxScene::resetFilm() {
    if (!flowOn()) {
        m_film = FloorFilm{};
        return;
    }
    const BoxGeometry g = readGeometry();
    const int n = static_cast<int>(std::lround(core::Tuning::instance().f("stain.flow_grid")));
    m_film.reset(n, 0.5 * g.innerWidth, readReliefParams(), filmSolid());
}

double BoxScene::warningGap() const {
    if (!(m_items & kFoodSoup)) return 1.0;  // T026：汤送走了，不预警
    if (useShallowWater()) return m_swe.rimGap(core::Tuning::instance().f("warn.film_mm") * 1e-3);
    // v0：汤面最高点在交线圆上、沿斜率方向最远处，那里的碗壁高度 a·r²
    const BowlShape b = readBowlShape();
    const Soup::State& s = m_soup.state();
    const double r = glm::length(Soup::footprintCenter(s, b)) + Soup::footprintRadius(s, b);
    return b.depth - b.a() * r * r;
}

void BoxScene::reset() {
    m_in = BoxInput{};
    m_geffPrev = m_geffCurr = m_in.effectiveGravity();
    const BowlShape b = readBowlShape();
    const SoupParams p = readSoupParams();
    m_soup.reset(b, p);
    m_soupPrev = m_soup.state();
    m_sweGridN = static_cast<int>(std::lround(core::Tuning::instance().f("soup.grid_n")));
    m_swe.reset(b, p, m_sweGridN);
    m_swePrev = m_swe.depths();
    m_cont = readContainerParams();  // T024：画面上的容器和碰撞用同一组参数（都在复位时定下来）
    // T026：装哪几样。旧清单：汤 + 薯条，三个容器是空摆设；别的清单：容器跟着餐品走（box.layout = 0 时没有新容器）
    m_items = m_menu;
    if (m_menu == kFoodLegacy) {
        m_containers = kFoodAll;
    } else {
        if (core::Tuning::instance().f("box.layout") < 0.5) m_items &= kFoodLegacy;
        m_containers = m_items;
    }
    m_removedFraction.fill(1.0);
    FriesParams fp = readFriesParams();
    if (!(m_items & kFoodFries)) {  // 没有薯条：一根都不撒（碰撞体照样建，液滴、液膜要用）
        fp.count = fp.bucketStand = fp.bucketUpper = fp.looseCount = 0;
        fp.settleTime = 0.0;
    }
    m_fries.reset(layoutFor(false), fp);
    if (m_items & kFoodDumpling) m_dumplings.reset(layoutFor(true), readDumplingParams());
    else m_dumplings = Fries{};
    m_cola = SealedLiquid{};
    m_tubLiquid = SealedLiquid{};
    if (m_items & kFoodCola) m_cola.reset(readColaParams(m_cont));
    if (m_items & kFoodTub) m_tubLiquid.reset(readTubParams(m_cont));
    resetStain();
    m_warning.reset();
}

void BoxScene::step(const BoxInput& in, double dt) {
    m_in = in;
    m_geffPrev = m_geffCurr;
    m_geffCurr = in.effectiveGravity();
    const BowlShape b = readBowlShape();
    const SoupParams p = readSoupParams();
    const glm::dvec3 g(m_geffCurr);
    const bool soupIn = (m_items & kFoodSoup) != 0;  // T026：汤送走以后不再推进（也不会再洒）
    if (soupIn) {
        // 两个模型都推进（v0 几乎不花时间），吃同样的输入，这样切换 soup.model 时看到的是同一段历史下的两种结果
        m_soupPrev = m_soup.state();
        m_soup.step(g, b, p, dt);
        // v1 的网格是按碗的尺寸和格数建的：面板里改了这些，就重新建网格、重新装汤
        const int gridN = static_cast<int>(std::lround(core::Tuning::instance().f("soup.grid_n")));
        if (gridN != m_sweGridN || b.radius != m_swe.bowl().radius || b.depth != m_swe.bowl().depth) {
            m_sweGridN = gridN;
            m_swe.reset(b, p, gridN);
        }
        m_swePrev = m_swe.depths();
        m_swe.step(g, p, dt);
    }
    m_fries.step(in, readFriesParams(), dt);
    // T026：煎饺（盘子拿走以后，掉在箱底的照样动）
    if (!m_dumplings.bodies().empty()) m_dumplings.step(in, readDumplingParams(), dt);

    // 湿痕（T008）：只有 v1 知道汤从碗沿的哪里流出去。面板里改了箱子或碗的尺寸就重新开始
    const BoxGeometry geo = readGeometry();
    if (m_stain.halfWidth() != 0.5 * geo.innerWidth || m_stain.keepOut() != geo.bowlRadius + geo.bowlThickness ||
        m_stain.fallHeight() != geo.bowlDepth + geo.bowlThickness)
        resetStain();
    // 飞溅粒子（T022）：溢出事件拆成液滴，落地时画湿痕（D084）；关掉时走 T008 的老路
    const auto& tu = core::Tuning::instance();
    const bool splashOn = tu.f("splash.enabled") > 0.5;
    const bool toStain = tu.f("splash.stain_from_drops") > 0.5;
    const StainParams sp = readStainParams();
    const bool hasEvents = soupIn && useShallowWater() && !m_swe.spillEvents().empty();
    if (hasEvents && !(splashOn && toStain))
        for (const SoupSwe::SpillEvent& e : m_swe.spillEvents()) m_stain.deposit(e, g, sp);
    if ((hasEvents && splashOn) || m_splash.alive() > 0) {
        static const std::vector<SoupSwe::SpillEvent> kNone;
        const auto t0 = std::chrono::steady_clock::now();
        SplashParams splashParams = readSplashParams();
        splashParams.sourceWidth = m_swe.cellSize();
        m_splash.step(hasEvents && splashOn ? m_swe.spillEvents() : kNone, g, dt, splashParams, splashWorld(),
                      m_stain, sp, splashOn && toStain);
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        m_splashUs += us;
        m_splashUsMax = std::max(m_splashUsMax, us);
        ++m_splashSteps;
    }
    // T026 修订：有盖的可乐、酸辣粉。漏出来的从顶部盖缝 / 吸管孔处变成液滴滴落到箱底（不再凭空从碗底冒湿痕）
    std::vector<Splash::ExternalEvent> sealedLeaks;
    const auto sealedStep = [&](SealedLiquid& liq, const SealedLiquidParams& lp, double cx, double cz, double rimR,
                                double exitY, double baseR, bool topHole) {
        liq.step(g, lp, dt);
        for (const SealedLiquid::Leak& l : liq.leaks()) {
            const double len = glm::length(l.at);
            const glm::dvec2 dir = len > 1e-9 ? l.at / len : glm::dvec2(1.0, 0.0);
            if (splashOn && toStain) {
                Splash::ExternalEvent ev;
                ev.volume = l.volume;
                const double outV = std::clamp(l.speed, 0.14, 0.55);
                if (topHole) {
                    ev.pos = glm::dvec3(cx + l.at.x, exitY, cz + l.at.y);
                    ev.vel = glm::dvec3(dir.x * std::max(outV, 0.35), 0.12, dir.y * std::max(outV, 0.35));
                } else {
                    // 酸辣粉盖缝：紧贴碗口盖子接缝外缘（高 exitY = floorY + tub.h）朝外挤出、弧线滴落到箱底
                    ev.pos = glm::dvec3(cx + dir.x * (rimR + 0.004), exitY, cz + dir.y * (rimR + 0.004));
                    ev.vel = glm::dvec3(dir.x * outV, -0.04, dir.y * outV);
                }
                sealedLeaks.push_back(ev);
            } else {
                const double lim = 0.5 * geo.innerWidth - 0.005;
                const glm::dvec2 at = glm::clamp(glm::dvec2(cx, cz) + dir * (baseR + 0.004), glm::dvec2(-lim), glm::dvec2(lim));
                m_stain.depositAt(at, glm::dvec2(0.0), l.volume, sp);
            }
        }
    };
    if (m_items & kFoodCola)
        sealedStep(m_cola, readColaParams(m_cont), m_cont.cup.cx, m_cont.cup.cz, m_cont.cup.r1,
                   m_cont.floorY + m_cont.cup.h + m_cont.cup.lidH + 0.004, m_cont.cup.r0, true);
    if (m_items & kFoodTub)
        sealedStep(m_tubLiquid, readTubParams(m_cont), m_cont.tub.cx, m_cont.tub.cz, m_cont.tub.r,
                   m_cont.floorY + m_cont.tub.h, m_cont.tub.r0, false);
    if (!sealedLeaks.empty()) {
        SplashParams splashParams = readSplashParams();
        splashParams.sourceWidth = m_swe.cellSize();
        m_splash.emitExternal(sealedLeaks, g, dt, splashParams, splashWorld(), m_stain, sp, true);
    }
    // T025：这一步落到箱底的汤铺进液膜网格，再让液膜流一步。关着时照样清空「本步新斑点」
    if (flowOn()) {
        if (m_film.empty()) resetFilm();  // F1 里刚打开：从现在起开始流（之前落的不在网格里）
        const auto t0 = std::chrono::steady_clock::now();
        for (const StainSplat& s : m_stain.recent()) m_film.addSplat(s);
        m_film.step(g, dt, readFilmParams());
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (m_film.lastSubsteps() > 0) {
            m_filmUs += us;
            m_filmUsMax = std::max(m_filmUsMax, us);
            ++m_filmSteps;
            m_filmSubsteps += m_film.lastSubsteps();
        }
    }
    m_stain.clearRecent();
    m_warning.update(warningGap(), readWarningParams(), dt);
}

double BoxScene::soupFraction() const {
    return useShallowWater() ? m_swe.fraction() : m_soup.fraction(readBowlShape());
}

double BoxScene::soupVolume() const { return useShallowWater() ? m_swe.volume() : m_soup.volume(readBowlShape()); }

void BoxScene::registerMetrics(core::Metrics& m) {
    m_cols.volume = m.column("soup.volume_ml");
    m_cols.fraction = m.column("soup.fraction");
    m_cols.slopeX = m.column("soup.slope_x");
    m_cols.slopeZ = m.column("soup.slope_z");
    m_cols.ripple = m.column("soup.ripple_mm");
    m_cols.rimGap = m.column("soup.rim_gap_mm");
    m_cols.friesIn = m.column("fries.in_count");
    m_cols.friesFraction = m.column("fries.fraction");
    m_cols.friesKe = m.column("fries.ke_mj");
    m_cols.friesAwake = m.column("fries.awake");
    m_cols.warnGap = m.column("warn.gap_mm");
    m_cols.warnActive = m.column("warn.active");
    m_cols.warnLevel = m.column("warn.level");
    m_cols.stainVolume = m.column("stain.volume_ml");
    m_cols.stainArea = m.column("stain.wet_area_cm2");
    m_cols.stainPeak = m.column("stain.peak_mm");
    m_cols.stainCx = m.column("stain.cx_cm");
    m_cols.stainCz = m.column("stain.cz_cm");
    if (flowOn()) {  // 关着时不加列：旧回放的 CSV 逐字节相同
        m_cols.stainMobile = m.column("stain.mobile_ml");
        m_cols.stainSpeed = m.column("stain.speed_mm_s");
        m_cols.stainSub = m.column("stain.substeps");
        m_cols.stainMaxU = m.column("stain.max_speed_mm_s");
    }
    m_cols.splashAlive = m.column("splash.alive");
    m_cols.splashSpawned = m.column("splash.spawned");
    m_cols.splashAir = m.column("splash.air_ml");
    m_cols.splashLanded = m.column("splash.landed_ml");
    m_cols.splashTray = m.column("splash.tray_ml");
    m_cols.splashFallback = m.column("splash.fallback_ml");
    if (m_menu & (kFoodCola | kFoodDumpling | kFoodTub)) {  // T026：一局三单的清单才有（旧回放的 CSV 不变）
        m_cols.foodCola = m.column("food.cola");
        m_cols.foodDumpling = m.column("food.dumpling");
        m_cols.foodTub = m.column("food.tub");
        m_cols.foodLeak = m.column("food.leak_ml");
    }
}

void BoxScene::writeMetrics(core::Metrics& m) const {
    m.set(m_cols.volume, soupVolume() * 1e6);  // m³ → mL
    m.set(m_cols.fraction, itemFraction(kFoodSoup));  // T026：汤送走以后停在送走那一刻的值
    m.set(m_cols.friesIn, m_fries.inTrayCount());
    m.set(m_cols.friesFraction, itemFraction(kFoodFries));
    m.set(m_cols.friesKe, m_fries.kineticEnergy() * 1e3);  // J → mJ
    m.set(m_cols.friesAwake, m_fries.awakeCount());
    m.set(m_cols.warnGap, warningGap() * 1e3);
    m.set(m_cols.warnActive, m_warning.active() ? 1.0 : 0.0);
    m.set(m_cols.warnLevel, m_warning.level());
    m.set(m_cols.stainVolume, m_stain.volume() * 1e6);  // m³ → mL（流动开着时和液膜网格的体积相等：落下来的都铺进去了）
    if (flowOn() && !m_film.empty()) {
        // T025：湿面积（湿过的格子，只增不减）、最厚处（现在的，不再只增不减）、重心都按流动之后的液膜算
        m.set(m_cols.stainArea, m_film.wetArea() * 1e4);
        m.set(m_cols.stainPeak, m_film.peak() * 1e3);
        m.set(m_cols.stainCx, m_film.centroid().x * 100.0);
        m.set(m_cols.stainCz, m_film.centroid().y * 100.0);
        m.set(m_cols.stainMobile, m_film.mobileVolume(readFilmParams()) * 1e6);
        m.set(m_cols.stainSpeed, m_film.meanSpeed() * 1e3);  // m/s → mm/s
        m.set(m_cols.stainSub, m_film.lastSubsteps());
        m.set(m_cols.stainMaxU, m_film.maxSpeed() * 1e3);
    } else {
        m.set(m_cols.stainArea, m_stain.wetArea() * 1e4);   // m² → cm²
        m.set(m_cols.stainPeak, m_stain.peak() * 1e3);      // m → mm
        m.set(m_cols.stainCx, m_stain.centroid().x * 100.0);  // m → cm
        m.set(m_cols.stainCz, m_stain.centroid().y * 100.0);
    }
    m.set(m_cols.splashAlive, m_splash.alive());
    m.set(m_cols.splashSpawned, static_cast<double>(m_splash.spawned()));
    m.set(m_cols.splashAir, m_splash.airVolume() * 1e6);  // m³ → mL
    m.set(m_cols.splashLanded, m_splash.landedVolume() * 1e6);
    m.set(m_cols.splashTray, m_splash.trayVolume() * 1e6);
    m.set(m_cols.splashFallback, m_splash.fallbackVolume() * 1e6);
    if (m_cols.foodCola >= 0) {
        m.set(m_cols.foodCola, itemFraction(kFoodCola));
        m.set(m_cols.foodDumpling, itemFraction(kFoodDumpling));
        m.set(m_cols.foodTub, itemFraction(kFoodTub));
        m.set(m_cols.foodLeak, leakedVolume() * 1e6);  // m³ → mL
    }
    if (useShallowWater()) {
        // v1：斜率取汤面的最小二乘平面（和 v0 的斜率可比）；波纹 = 汤面偏离这个平面的均方根
        const SoupSwe::SurfaceFit fit = m_swe.fitPlane();
        m.set(m_cols.slopeX, fit.slope.x);
        m.set(m_cols.slopeZ, fit.slope.y);
        m.set(m_cols.ripple, fit.rippleRms * 1e3);
        m.set(m_cols.rimGap, m_swe.rimGap() * 1e3);
    } else {
        // v0：平面没有波纹。汤面最高点在交线圆上、沿斜率方向最远处，那里的碗壁高度 a·r²
        const BowlShape b = readBowlShape();
        const Soup::State& s = m_soup.state();
        const double r = glm::length(Soup::footprintCenter(s, b)) + Soup::footprintRadius(s, b);
        m.set(m_cols.slopeX, s.slope.x);
        m.set(m_cols.slopeZ, s.slope.y);
        m.set(m_cols.ripple, 0.0);
        m.set(m_cols.rimGap, (b.depth - b.a() * r * r) * 1e3);
    }
}

void BoxScene::initGL() {
    m_glTried = true;
    m_lambert.load("shaders/lambert.vert", "shaders/lambert.frag");
    m_soupShader.load("shaders/soup.vert", "shaders/soup.frag");
    m_floorShader.load("shaders/lambert.vert", "shaders/box_floor.frag");  // 箱底复用 lambert 的顶点着色器
    m_borderShader.load("shaders/warn_border.vert", "shaders/warn_border.frag");
    m_envShader.load("shaders/sky.vert", "shaders/ibl/box_env.frag");  // T020
    m_matShader.load("shaders/box_mat.vert", "shaders/box_mat.frag");  // T023
    initMaterials();
    glCreateVertexArrays(1, &m_emptyVao);
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> i;
    gfx::Mesh::cubeData(v, i);
    m_cube.create(v, i);
    // 单位圆盘（y = 0，法线朝上）：汤面用一个仿射矩阵把它放到交线圆上
    v.clear();
    i.clear();
    addLathe([](float s) { return glm::vec4(s, 0.0f, 0.0f, 1.0f); }, 48, 1, v, i);
    m_disc.create(v, i);
}

// ---- T023：箱内材质 ----
// 程序化贴图在 CPU 上生成一次（512²，带固定种子，每次启动都一样），CC0 素材从 assets/textures/ 读。
// 两套都上传成 GL 纹理常驻显存，boxmat.source 切换时只是换绑哪一套，不用重新生成。
void BoxScene::initMaterials() {
    constexpr int kSize = 512;
    const auto t0 = std::chrono::steady_clock::now();
    // 铝箔单独生成（updateProcFoil：它的参数能在 F1 里改，改了要重新生成）
    const materials::MaterialImages proc[kMatCount] = {
        materials::MaterialImages{}, materials::makePorcelain(kSize, 23u),
        materials::makePaper(kSize, 37u), materials::makeFries(kSize, 41u)};
    for (int k = 0; k < kMatCount; ++k) {
        if (!proc[k].normal.valid()) continue;
        if (proc[k].albedo.valid()) m_procTex[k].albedo.create(proc[k].albedo, true);
        m_procTex[k].normal.create(proc[k].normal, false);
        m_procTex[k].rough.create(proc[k].roughness, false);
    }
    gfx::Image white;
    white.width = white.height = 1;
    white.channels = 3;
    white.data = {255, 255, 255};
    m_white.create(white, true);
    updateProcFoil();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "[INFO] 箱内材质：程序化贴图 4 种 × %d²，生成 + 上传 %.0f ms\n", kSize, ms);
    // CC0 素材在第一次切到 boxmat.source = 1 时才读（renderTo），平时启动不多花时间；薯条没有素材
}

void BoxScene::updateProcFoil() {
    const auto& tu = core::Tuning::instance();
    const int style = tu.f("boxmat.foil_style") > 0.5 ? 1 : 0;
    materials::BagFoilParams p;
    p.texMm = static_cast<float>(tu.f("boxmat.foil_tile") * 1000.0);
    p.ribMm = static_cast<float>(tu.f("boxmat.foil_rib_mm"));
    p.ribBandwidth = static_cast<float>(tu.f("boxmat.foil_rib_bw"));
    p.ribLongMm = static_cast<float>(tu.f("boxmat.foil_rib_long_mm"));
    p.ribShortMm = static_cast<float>(tu.f("boxmat.foil_rib_short_mm"));
    p.ribLongShare = static_cast<float>(tu.f("boxmat.foil_rib_long_share"));
    p.ribSlope = static_cast<float>(tu.f("boxmat.foil_rib_slope"));
    p.speckMm = static_cast<float>(tu.f("boxmat.foil_speck_mm"));
    p.speckSlope = static_cast<float>(tu.f("boxmat.foil_speck_slope"));
    p.waveMm = static_cast<float>(tu.f("boxmat.foil_wave_mm"));
    p.waveSlope = static_cast<float>(tu.f("boxmat.foil_wave_slope"));
    p.roughness = static_cast<float>(tu.f("boxmat.foil_rough_base"));
    const float strength = static_cast<float>(tu.f("boxmat.foil_normal"));
    if (style == m_foilStyleBuilt && (style == 0 || (p == m_foilParams && strength == m_foilStrengthBuilt))) return;
    constexpr int kSize = 512;
    const auto t0 = std::chrono::steady_clock::now();
    MatTextures& t = m_procTex[kFoil];
    if (style == 0) {
        const materials::MaterialImages m = materials::makeFoil(kSize, 11u);
        t.normal.create(m.normal, false);
        t.rough.create(m.roughness, false);
    } else {
        const materials::MaterialImages m = materials::makeBagFoil(kSize, 11u, p);
        t.normal.create(m.normal, false);
        t.rough.create(m.roughness, false);
        // 粗糙度的 mip 不让 GPU 自动平均，换成「这一级覆盖范围内褶皱的坡度方差」加进去的版本
        const std::vector<gfx::Image> mips = materials::roughnessMips(m.normal, m.roughness, strength);
        for (size_t k = 0; k < mips.size(); ++k) t.rough.setLevel(static_cast<int>(k) + 1, mips[k]);
    }
    m_foilStyleBuilt = style;
    m_foilParams = p;
    m_foilStrengthBuilt = strength;
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "[INFO] 箱内材质：程序化铝箔（%s）%d²，生成 %.0f ms\n", style ? "保温袋铝膜" : "揉皱铝箔", kSize, ms);
}

void BoxScene::loadCc0(MatKind kind, const std::string& name) {
    MatTextures& t = m_cc0Tex[kind];
    // 和 shaders/、config/ 一样相对项目根目录（--root；试玩包里是 exe 所在目录），不依赖当前工作目录
    const std::string base = core::projectPath("assets/textures/" + name + "/" + name + "_1K-JPG_");
    const gfx::Image color = gfx::loadImage(base + "Color.jpg", 3);
    const gfx::Image normal = gfx::loadImage(base + "NormalGL.jpg", 3);
    const gfx::Image rough = gfx::loadImage(base + "Roughness.jpg", 1);
    if (!normal.valid() || !rough.valid()) {
        t.normal.destroy();
        t.rough.destroy();
        std::fprintf(stderr, "[WARN] 读不到 CC0 贴图 %s*.jpg，这种材料退回程序化贴图\n", base.c_str());
        return;
    }
    if (color.valid()) t.albedo.create(color, true);
    t.normal.create(normal, false);
    t.rough.create(rough, false);
    std::fprintf(stderr, "[INFO] 箱内材质：读入 CC0 贴图 %s（%d×%d）\n", name.c_str(), normal.width, normal.height);
}

bool BoxScene::matOn() const {
    return core::Tuning::instance().f("boxmat.enabled") > 0.5 && m_matShader.loaded() && m_white.valid();
}

bool BoxScene::bindShellFoil(gfx::Shader& shader) const {
    if (!matOn()) return false;
    shader.use();
    bindMaterial(shader, kFoil);
    shader.set("uObjSpace", 1.0f);  // 贴图随盖板一起转动
    return true;
}

void BoxScene::bindMaterial(gfx::Shader& sh, MatKind kind) const {
    const auto& tu = core::Tuning::instance();
    static const char* kPrefix[kMatCount] = {"boxmat.foil", "boxmat.bowl", "boxmat.paper", "boxmat.fry"};
    const bool cc0 = tu.f("boxmat.source") > 0.5 && m_cc0Tex[kind].valid();
    const MatTextures& t = cc0 ? m_cc0Tex[kind] : m_procTex[kind];
    (t.albedo.valid() ? t.albedo : m_white).bind(1);
    t.normal.bind(2);
    t.rough.bind(3);
    const std::string p = kPrefix[kind];
    sh.set("uMaterial", static_cast<float>(kind));
    sh.set("uObjSpace", kind == kFries ? 1.0f : 0.0f);
    sh.set("uTile", static_cast<float>(tu.f(p + "_tile")));
    sh.set("uNormalStrength", static_cast<float>(tu.f(p + "_normal")));
    sh.set("uRoughScale", static_cast<float>(tu.f(p + "_rough")));
    const char* colorKey = kind == kFoil ? "boxmat.foil_color" : kind == kPorcelain ? "boxmat.bowl_color"
                         : kind == kPaper ? "fries.tray_color" : "fries.color";
    sh.set("uColor", toVec3(tu.color(colorKey)));
    if (kind == kFoil) sh.set("uFoilMetal", static_cast<float>(tu.f("boxmat.foil_metal")));
}

// 溢出预警（T008）：在箱子画面的最上层叠一圈红色边框。
// T019：边框是界面元素，画在色调映射之后的窗口上（视口已经是保温箱这一格），颜色不受曝光和色调曲线影响
void BoxScene::drawWarningBorder(int x, int y, int w, int h, double alpha) {
    const float level = static_cast<float>(glm::mix(m_warning.levelPrev(), m_warning.level(), alpha));
    if (level < 0.005f || !m_borderShader.loaded()) return;
    const auto& tu = core::Tuning::instance();
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    m_borderShader.use();
    // gl_FragCoord 是窗口坐标，减去格子的左下角才是格子里的坐标
    m_borderShader.set("uOrigin", glm::vec2(static_cast<float>(x), static_cast<float>(y)));
    m_borderShader.set("uSize", glm::vec2(static_cast<float>(w), static_cast<float>(h)));
    m_borderShader.set("uWidth", static_cast<float>(tu.f("warn.border_px")));
    m_borderShader.set("uLevel", level);
    m_borderShader.set("uColor", toVec3(tu.color("warn.color")));
    glBindVertexArray(m_emptyVao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDisable(GL_BLEND);
}

float BoxScene::lidVisibility(float zoom, float open, float fadeFraction) {
    // 镜头转离车尾、盖板抬离视线后才显现。两者共用同一个可见度，快慢调参都能走到端点。
    const float half = .5f * glm::clamp(fadeFraction, .05f, .3f);
    return glm::smoothstep(.5f-half, .5f+half, zoom) * glm::smoothstep(.45f, .85f, open);
}

float BoxScene::inspectionLight(float v, float closed, float fullyOpen, bool closing) {
    // 脉冲在盖板半显时达到峰值，两端斜率为零。返程只回到骑行亮度。
    const float pulse = closing ? 0.f : 4.f * v * (1.f-v);
    return glm::mix(glm::mix(1.f, fullyOpen, v), closed, pulse*pulse*pulse);
}

void BoxScene::setSettleLight(bool on, float visibility, float openFactor, bool closing) {
    m_settleLightOn = on;
    m_lidVisibility = on ? std::clamp(visibility, 0.f, 1.f) : 0.f;
    m_closing = closing;
    m_openFactor = std::clamp(openFactor, 0.0f, 1.0f);
}

void BoxScene::setSettleView(float zoomT, float orbitDeg) {
    m_settleZoom = std::clamp(zoomT, 0.0f, 1.0f);
    m_settleOrbitDeg = orbitDeg;
}

bool BoxScene::hasSoakedSolid(int items) const {
    // 箱底至少要有明显积汤（≥ 10 mL）才算「泡汤」，轻微溅几滴不算
    const bool hasLiquidOnFloor = (flowOn() && !m_film.empty())
                                      ? (m_film.volume() >= 10.0e-6 && m_film.wetArea() >= 2.0e-3)
                                      : (m_stain.volume() >= 10.0e-6 && m_stain.wetArea() >= 2.0e-3);
    if (!hasLiquidOnFloor) return false;

    auto solidTouchedWet = [&](const Fries& fr) -> bool {
        const int total = static_cast<int>(fr.bodies().size());
        // 至少要有一定比例的固体掉出容器（完好度 < 95%，避免 98% 五星好评被误判成泡汤）
        if (total <= 0 || fr.inTrayCount() >= total || fr.fraction() >= 0.95) return false;
        const BoxGeometry g = readGeometry();
        const double floorY = -0.5 * g.innerHeight;
        // 若箱底流动网格可用，逐个检查掉出容器且贴近箱底的刚体是否落在湿格上
        if (flowOn() && !m_film.empty()) {
            const int n = m_film.size();
            const double hw = m_film.halfWidth();
            const double dx = m_film.cellSize();
            const auto& wet = m_film.wetMask();
            for (const auto& b : fr.bodies()) {
                if (fr.isInTray(b) || b.pos.y > floorY + 0.095) continue;  // 仍在容器里或未落底
                const int ci = static_cast<int>(std::floor((b.pos.x + hw) / dx));
                const int cj = static_cast<int>(std::floor((b.pos.z + hw) / dx));
                for (int dj = -2; dj <= 2; ++dj) {
                    for (int di = -2; di <= 2; ++di) {
                        const int i = ci + di, j = cj + dj;
                        if (i >= 0 && i < n && j >= 0 && j < n && wet[static_cast<size_t>(j) * n + i]) {
                            return true;
                        }
                    }
                }
            }
            return false;
        }
        // 未开流动网格时（stain.flow = 0）：掉出容器且箱底有明显积汤即算泡汤
        return m_stain.volume() >= 10.0e-6;
    };

    if ((items & kFoodFries) && (m_items & kFoodFries) && solidTouchedWet(m_fries)) return true;
    if ((items & kFoodDumpling) && (m_items & kFoodDumpling) && solidTouchedWet(m_dumplings)) return true;
    return false;
}

glm::vec3 BoxScene::effectiveLightDir() const {
    const glm::vec3 base = boxLightDir();
    if (!m_settleLightOn || m_lidVisibility == 0.f) return base;
    // 箱盖铰链在 +z（车尾），前沿 -z 先抬起：主光随开合程度 k 从 -z 侧低角度扫入并抬升到正常展示方向
    const float k = m_openFactor;
    const float smooth = k * k * (3.0f - 2.0f * k);
    const glm::vec3 crack = glm::normalize(glm::vec3(base.x * 0.8f - 0.15f, 0.35f, -0.95f));
    const glm::vec3 open = glm::normalize(glm::vec3(base.x, 1.15f, base.z * 0.5f - 0.2f));
    return glm::normalize(glm::mix(base, glm::mix(crack, open, smooth), m_lidVisibility));
}

float BoxScene::effectiveLightMul() const {
    if (!m_settleLightOn) return 1.0f;
    const auto& tu = core::Tuning::instance();
    const float kClosed = static_cast<float>(tu.f("settle.light_closed"));
    const float kOpen = static_cast<float>(tu.f("settle.light_open"));
    return inspectionLight(m_lidVisibility, kClosed, kOpen, m_closing);
}

void BoxScene::setBoxLights(gfx::Shader& sh, const glm::vec3& eye) const {
    const auto& tu = core::Tuning::instance();
    const float mul = effectiveLightMul();
    sh.set("uLightDir", effectiveLightDir());  // 主光（投影子）
    sh.set("uSunColor", glm::vec3(static_cast<float>(tu.f("boxview.light_sun")) * mul));
    // T021：补光（pbr.glsl / soup.frag 的 uFill*），不投影子；辐照度为 0 时着色器整个跳过
    sh.set("uFillDir", boxLightDir("boxview.fill_x", "boxview.fill_z"));
    sh.set("uFillColor", glm::vec3(static_cast<float>(tu.f("boxview.fill_sun")) * mul));
    sh.set("uAmbientSky", glm::vec3(static_cast<float>(tu.f("boxview.light_sky")) * mul));
    sh.set("uAmbientGround", glm::vec3(static_cast<float>(tu.f("boxview.light_ground")) * mul));
    sh.set("uCamPos", eye);
    sh.set("uFogDensity", 0.0f);
    sh.set("uRoughness", static_cast<float>(tu.f("boxview.rough")));
    sh.set("uMetallic", 0.0f);
    // T021：采样箱内的阴影图（这一帧 renderTo 开头画好的）
    gfx::setShadowUniforms(sh, m_shadowU, false);
    gfx::bindShadowTexture(m_shadowU.on ? m_shadowMap.texture() : 0);
    // T020 + T027：箱内环境图的 IBL（结算开箱时漫反射与镜面反射随 mul 同步由暗变亮）
    gfx::IblUniforms ibl = m_iblU;
    if (m_settleLightOn) {
        ibl.diffuse *= mul;
        ibl.specular *= mul;
    }
    gfx::setIblUniforms(sh, ibl);
    gfx::bindIblTextures(ibl.on ? &m_ibl : nullptr);
}

void BoxScene::updateEnv(const BoxGeometry& g) {
    const auto& tu = core::Tuning::instance();
    m_iblU.on = false;
    if (tu.f("boxview.ibl") < 0.5 || !m_envShader.loaded()) return;
    // 从碗心（碗深的一半处）往外看；箱口是 y = 内高/2 平面上边长为内宽的正方形（箱子坐标系，原点在箱子中心）
    const glm::vec3 origin(0.0f, g.bowlBottomY() + 0.5f * g.bowlDepth, 0.0f);
    const float half = 0.5f * g.innerWidth, top = 0.5f * g.innerHeight;
    // 亮度：保持 T019 的意思——朝上的面收到 light_sky、朝下的面收到 light_ground。
    // 朝下的面只看得到箱壁和箱底 → 箱壁的亮度 = light_ground；
    // 朝上的面看到的余弦加权半球里，有比例 f 穿过箱口 → f·L_箱口 + (1 − f)·L_箱壁 = light_sky，反推 L_箱口
    const float wall = static_cast<float>(tu.f("boxview.light_ground"));
    const float sky = static_cast<float>(tu.f("boxview.light_sky"));
    const float f = gfx::openingFraction(origin, half, top, 4096);
    const float open = f > 1e-3f ? std::max(wall, (sky - (1.0f - f) * wall) / f) : sky;
    const float soft = static_cast<float>(tu.f("boxview.env_soft_mm") * 1e-3);
    const int size = static_cast<int>(std::lround(tu.f("boxview.env_size")));
    const std::array<float, 8> key{half, top, origin.y, open, wall, soft, static_cast<float>(size), 0.0f};
    if (!m_ibl.ready() || key != m_envKey || m_envProgram != m_envShader.id()) {
        m_envKey = key;
        m_envProgram = m_envShader.id();
        m_envSrc.ensure(size, static_cast<int>(std::floor(std::log2(static_cast<float>(size)))) + 1);
        gfx::renderToCube(m_envSrc, 0, m_envShader, [&](gfx::Shader& sh, int face) {
            sh.set("uFace", static_cast<float>(face));
            sh.set("uOrigin", origin);
            sh.set("uBoxHalf", half);
            sh.set("uBoxTop", top);
            sh.set("uSoft", soft);
            sh.set("uOpen", open);
            sh.set("uWall", wall);
        });
        m_envSrc.generateMips();
        gfx::Ibl::Sizes sz;
        sz.prefilter = std::min(sz.prefilter, size);
        std::fprintf(stderr, "[INFO] 箱内环境图：箱口占朝上半球的 %.1f%%（余弦加权），箱口亮度 %.3f、箱壁 %.3f\n",
                     f * 100.0f, open, wall);
        m_ibl.build(m_envSrc, sz, "保温箱");
    }
    m_iblU.on = m_ibl.ready();
    m_iblU.diffuse = 1.0f;
    m_iblU.specular = static_cast<float>(tu.f("boxview.ibl_specular"));
    m_iblU.saturation = 1.0f;
    m_iblU.maxMip = m_ibl.maxMip();
}

void BoxScene::drawSolids(const BoxGeometry& g, double alpha, bool shadowPass, bool walls) {
    // 调用前 solidShader() 已经 use()、设好 uViewProj（主 pass 还设好了灯光）。
    // T023：boxmat.enabled 时用材质着色器 box_mat，每种东西先 bindMaterial 换贴图；关着时和 T019 一样用 lambert 纯色
    const auto& tu = core::Tuning::instance();
    const bool mat = matOn();
    gfx::Shader& sh = mat ? m_matShader : m_lambert;
    auto box = [&](const glm::vec3& c, const glm::vec3& s, const glm::vec3& color) {
        sh.set("uModel", glm::translate(glm::mat4(1.0f), c) * glm::scale(glm::mat4(1.0f), s));
        if (!mat) sh.set("uColor", color);  // 材质着色器的颜色由 bindMaterial 给
        m_cube.draw();
    };
    // ---- 箱壁（没有盖子）。靠相机的后壁在主 pass 里最后半透明地画（剖开给人看的那面）；
    //      阴影 pass 里默认也不画它：灯在后上方，它的影子会盖住靠近相机的半个箱子（boxview.shadow_back_wall）----
    if (walls) {
        if (mat) bindMaterial(sh, kFoil);
        const float W = g.innerWidth, H = g.innerHeight, T = kWallThickness;
        const float hw = 0.5f * W;
        box({-hw - 0.5f * T, 0.0f, 0.0f}, {T, H, W + 2 * T}, kWallColor);  // 左
        box({hw + 0.5f * T, 0.0f, 0.0f}, {T, H, W + 2 * T}, kWallColor);   // 右
        box({0.0f, 0.0f, -hw - 0.5f * T}, {W, H, T}, kWallColor);          // 前（车头方向）
        if (shadowPass && tu.f("boxview.shadow_back_wall") > 0.5) box({0.0f, 0.0f, hw + 0.5f * T}, {W, H, T}, kWallColor);  // 后
    }

    // ---- 碗（T026：汤送走以后连碗一起拿走）----
    if (m_containers & kFoodSoup) {
        sh.set("uModel", glm::mat4(1.0f));
        if (mat) {
            bindMaterial(sh, kPorcelain);
            // 色带：碗沿（内壁最高处 = 碗底 + 碗深）往下 band_below_mm
            sh.set("uBandColor", toVec3(tu.color("boxmat.band_color")));
            sh.set("uBandY", g.bowlBottomY() + g.bowlDepth - static_cast<float>(tu.f("boxmat.band_below_mm") * 1e-3));
            sh.set("uBandHalf", static_cast<float>(0.5 * tu.f("boxmat.band_mm") * 1e-3));
        } else {
            sh.set("uColor", kBowlColor);
            sh.set("uRoughness", static_cast<float>(tu.f("boxview.bowl_rough")));
        }
        m_bowl.draw();
        if (!mat) sh.set("uRoughness", static_cast<float>(tu.f("boxview.rough")));
    }

    // ---- 纸盒和薯条（T007）：都是不透明的，在半透明的汤和后壁之前画 ----
    const glm::vec3 trayColor = toVec3(tu.color("fries.tray_color"));
    const std::vector<FriesAabb> tray = friesTrayPieces(m_fries.layout());
    if (mat && !tray.empty()) {
        bindMaterial(sh, kPaper);
        glm::dvec3 lo = tray[0].min, hi = tray[0].max;
        for (const FriesAabb& a : tray) {
            lo = glm::min(lo, a.min);
            hi = glm::max(hi, a.max);
        }
        sh.set("uTrayCenter", glm::vec3(0.5 * (lo + hi)));
        sh.set("uStripeColor", toVec3(tu.color("boxmat.tray_stripe")));
        sh.set("uInsideColor", toVec3(tu.color("boxmat.tray_inside")));
        sh.set("uStripePeriod", static_cast<float>(tu.f("boxmat.stripe_mm") * 1e-3));
        sh.set("uStripeDuty", static_cast<float>(tu.f("boxmat.stripe_duty")));
        sh.set("uTrayRound", 0.0f);
    }
    for (const FriesAabb& a : tray) box(glm::vec3(0.5 * (a.min + a.max)), glm::vec3(a.max - a.min), trayColor);
    // T024；T026 起薯条桶、三个容器各自可能已经被拿走了（drawContainers 里逐个判断）
    if (m_fries.layout().bucket || !m_fries.layout().extraSolids.empty()) drawContainers(sh, mat);
    // 薯条的样子（只影响画面，碰撞一直是胶囊）：0 = 胶囊；1 = 方条（T024 修订，人：「薯条看起来偏圆」）。
    // 方条的截面半边长 = 胶囊半径 × fry_side，比胶囊略细，四个圆角只比胶囊多出约 0.5 mm；
    // 两头切平，端面在胶囊半球里面一点（半长 = 圆柱段半长 + 半径 × fry_end），看起来和碰撞对得上
    const std::array<double, 6> fryKey = {m_fries.radius(), m_fries.halfLength(), std::round(tu.f("boxmat.fry_shape")),
                                          tu.f("boxmat.fry_side"), tu.f("boxmat.fry_corner"), tu.f("boxmat.fry_end")};
    if (!m_capsule.valid() || m_fryMeshKey != fryKey) {
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        const float r = static_cast<float>(m_fries.radius()), hl = static_cast<float>(m_fries.halfLength());
        if (fryKey[2] > 0.5) {
            const float a = r * static_cast<float>(fryKey[3]);
            fryMeshData(a, a * static_cast<float>(fryKey[4]), hl + r * static_cast<float>(fryKey[5]), 4, v, i);
        } else {
            capsuleMeshData(r, hl, 10, 18, v, i);
        }
        m_capsule.create(v, i);
        m_fryMeshKey = fryKey;
    }
    const glm::vec3 fryColor = toVec3(tu.color("fries.color"));
    const float variation = static_cast<float>(tu.f("boxmat.fry_variation"));
    if (mat) {
        bindMaterial(sh, kFries);
        sh.set("uHalfLen", static_cast<float>(m_fries.halfLength()));
        sh.set("uTipDark", static_cast<float>(tu.f("boxmat.fry_tip_dark")));
    } else {
        sh.set("uColor", fryColor);
    }
    const auto& curr = m_fries.bodies();
    const auto& prev = m_fries.prevBodies();
    for (size_t k = 0; k < curr.size(); ++k) {
        // 渲染插值：在上一个物理步和这一个物理步之间取 alpha
        const FriesBody& b1 = curr[k];
        const FriesBody& b0 = k < prev.size() ? prev[k] : b1;
        const glm::vec3 pos(glm::mix(b0.pos, b1.pos, alpha));
        const glm::quat rot(glm::slerp(b0.rot, b1.rot, alpha));
        const glm::mat4 r = glm::toMat4(rot);
        sh.set("uModel", glm::translate(glm::mat4(1.0f), pos) * r);
        if (mat) {
            // 每根薯条深浅不一（T023）：按编号算一个 −1..1 的数（不用随机数发生器，只影响画面）。
            // 深的那几根同时偏褐：蓝、绿分量降得更多
            const float h = std::fmod(std::sin(static_cast<float>(k) * 12.9898f + 4.1414f) * 43758.5453f, 1.0f);
            const float d = variation * (2.0f * std::fabs(h) - 1.0f);
            sh.set("uColor", glm::clamp(fryColor * glm::vec3(1.0f + d, 1.0f + 1.3f * d, 1.0f + 2.0f * d), 0.0f, 1.0f));
            sh.set("uNormalMat", r);  // 只有旋转：法线矩阵就是旋转本身
        }
        m_capsule.draw();
    }
    // ---- T026 修订：月牙形煎饺（平底贴在本体 z = +r，顶部 -z 捏合褶边，底部金黄焦脆）----
    const auto& dumps = m_dumplings.bodies();
    if (!dumps.empty()) {
        const double widen = tu.f("dumpling.width"), flat = tu.f("dumpling.flat");
        const std::array<double, 4> dumpKey = {m_dumplings.radius(), m_dumplings.halfLength(), widen, flat};
        if (!m_dumplingMesh.valid() || m_dumplingKey != dumpKey) {
            std::vector<gfx::Vertex> v;
            std::vector<uint32_t> i;
            dumplingMeshData(static_cast<float>(m_dumplings.radius()), static_cast<float>(m_dumplings.halfLength()),
                             static_cast<float>(widen), static_cast<float>(flat), v, i);
            m_dumplingMesh.create(v, i);
            m_dumplingKey = dumpKey;
        }
        const glm::vec3 dumpColor = toVec3(tu.color("dumpling.color"));
        const glm::vec3 searColor = toVec3(tu.color("dumpling.sear_color"));
        if (mat) {
            bindMaterial(sh, kFries);
            sh.set("uMaterial", 4.0f);  // 煎饺专用着色：焦黄锅贴底 + 熟面皮 + 微白褶边
            sh.set("uSearColor", searColor);
            sh.set("uDumplingR", static_cast<float>(m_dumplings.radius()));
            sh.set("uNormalStrength", static_cast<float>(tu.f("boxmat.fry_normal")) * 0.45f);
        }
        const auto& dprev = m_dumplings.prevBodies();
        for (size_t k = 0; k < dumps.size(); ++k) {
            const FriesBody& b1 = dumps[k];
            const FriesBody& b0 = k < dprev.size() ? dprev[k] : b1;
            const glm::vec3 pos(glm::mix(b0.pos, b1.pos, alpha));
            const glm::mat4 r = glm::toMat4(glm::quat(glm::slerp(b0.rot, b1.rot, alpha)));
            sh.set("uModel", glm::translate(glm::mat4(1.0f), pos) * r);
            // 每只煎饺有一点点煎烤深浅差异
            const float h = std::fmod(std::sin(static_cast<float>(k) * 19.37f + 1.73f) * 43758.5453f, 1.0f);
            const float d = 0.05f * (2.0f * std::fabs(h) - 1.0f);
            sh.set("uColor", glm::clamp(dumpColor * glm::vec3(1.0f + d, 1.0f + 1.1f * d, 1.0f + 1.4f * d), 0.0f, 1.0f));
            if (mat) sh.set("uNormalMat", r);
            m_dumplingMesh.draw();
        }
    }
}

void BoxScene::updateContainerMeshes() {
    if (m_contValid && m_contBuilt == m_cont) return;
    const auto make = [](gfx::Mesh& mesh, const MeshData& d) { mesh.create(d.v, d.i); };
    MeshData bucket;
    FryBucket(m_cont.bucket).meshData(bucket.v, bucket.i);  // T026：按参数建（薯条桶可能已经被拿走了）
    make(m_bucketMesh, bucket);
    const double y0 = m_cont.floorY;
    make(m_cupBody, cupBodyMesh(m_cont.cup, y0));
    make(m_cupLid, cupLidMesh(m_cont.cup, y0));
    make(m_straw, strawMesh(m_cont.cup, y0));
    make(m_tubBody, tubBodyMesh(m_cont.tub, y0));
    make(m_tubLid, tubLidMesh(m_cont.tub, y0));
    make(m_plateMesh, plateMesh(m_cont.plate, y0));
    m_contBuilt = m_cont;
    m_contValid = true;
}

// T024：薯条桶用纸（印花 + 竖条纹绕桶一圈，里面白纸），可乐杯、塑料盒是塑料（借瓷釉的贴图、调成塑料的颜色和粗糙度），
// 盘子是白瓷（和碗一套，盘沿一圈色带）。全部在箱子坐标里，模型矩阵是单位阵
void BoxScene::drawContainers(gfx::Shader& sh, bool mat) {
    updateContainerMeshes();
    const auto& tu = core::Tuning::instance();
    sh.set("uModel", glm::mat4(1.0f));
    constexpr float kNoBand = -100.0f;  // 色带放到箱子外面 = 没有色带
    // ---- 薯条桶（T026：送走以后不画；下面三个容器同理）----
    if (m_fries.layout().bucket) {
        const FryBucket& bk = *m_fries.layout().bucket;
        if (mat) {
            bindMaterial(sh, kPaper);
            sh.set("uTrayCenter", glm::vec3(bk.toBox({0.0, 0.5 * bk.height(), 0.0})));
            sh.set("uStripeColor", toVec3(tu.color("boxmat.tray_stripe")));
            sh.set("uInsideColor", toVec3(tu.color("boxmat.tray_inside")));
            sh.set("uStripeDuty", static_cast<float>(tu.f("boxmat.stripe_duty")));
            // 条纹绕桶一圈：取整数条，接缝处才对得上
            const double meanR = 0.25 * (bk.params().topW + bk.params().topD);
            const double count = std::max(1.0, std::round(2.0 * 3.14159265358979 * meanR / (tu.f("boxmat.stripe_mm") * 1e-3)));
            sh.set("uStripePeriod", static_cast<float>(tu.f("boxmat.stripe_mm") * 1e-3));
            sh.set("uTrayRound", 1.0f);
            sh.set("uStripeCount", static_cast<float>(count));
        } else {
            sh.set("uColor", toVec3(tu.color("fries.tray_color")));
        }
        m_bucketMesh.draw();
    }
    // ---- 塑料：可乐杯（杯身 + 色带）、杯盖、吸管、塑料盒、盒盖 ----
    const auto plastic = [&](const gfx::Mesh& mesh, const char* colorKey, float bandY, float bandHalf) {
        if (mat) {
            bindMaterial(sh, kPorcelain);
            sh.set("uRoughScale", static_cast<float>(tu.f("boxmat.bowl_rough") * tu.f("cont.plastic_rough")));
            sh.set("uBandColor", toVec3(tu.color("cont.cup_band_color")));
            sh.set("uBandY", bandY);
            sh.set("uBandHalf", bandHalf);
        }
        sh.set("uColor", toVec3(tu.color(colorKey)));
        mesh.draw();
    };
    const float y0 = static_cast<float>(m_cont.floorY);
    if (m_containers & kFoodCola) {
        plastic(m_cupBody, "cont.cup_color", y0 + 0.55f * static_cast<float>(m_cont.cup.h),
                static_cast<float>(0.5 * tu.f("cont.cup_band_mm") * 1e-3));
        plastic(m_cupLid, "cont.lid_color", kNoBand, 0.0f);
        plastic(m_straw, "cont.straw_color", kNoBand, 0.0f);
    }
    if (m_containers & kFoodTub) {
        plastic(m_tubBody, "cont.tub_color", kNoBand, 0.0f);
        plastic(m_tubLid, "cont.tub_lid_color", kNoBand, 0.0f);
    }
    // ---- 盘子：白瓷，盘沿一圈色带（和碗同一种颜色）----
    if (!(m_containers & kFoodDumpling)) return;
    if (mat) {
        bindMaterial(sh, kPorcelain);
        sh.set("uBandColor", toVec3(tu.color("boxmat.band_color")));
        sh.set("uBandY", y0 + static_cast<float>(m_cont.plate.h) - 0.0015f);
        sh.set("uBandHalf", 0.0015f);
    } else {
        sh.set("uColor", kBowlColor);
    }
    m_plateMesh.draw();
}

void BoxScene::renderShadowMap(const BoxGeometry& g, double alpha) {
    const auto& tu = core::Tuning::instance();
    // 正交投影罩住整个箱子：中心 = 箱子中心（箱子坐标系原点），半宽 = 外壳对角线的一半再留 2 cm
    const float outer = g.innerWidth + 2.0f * kWallThickness;
    const float radius = 0.5f * std::sqrt(2.0f * outer * outer + (g.innerHeight + 2.0f * kWallThickness) * (g.innerHeight + 2.0f * kWallThickness)) + 0.02f;
    const int size = static_cast<int>(std::lround(tu.f("boxview.shadow_size")));
    // 只有主光投影子：站在主光的方向上看箱子，只写深度（T027：结算开盖时阴影随主光方向扫动）
    const gfx::ShadowFrustum f = gfx::directionalShadow(effectiveLightDir(), glm::vec3(0.0f), radius, size, radius + 0.1f, radius + 0.1f);
    if (!m_shadowMap.begin(size)) return;
    gfx::Shader& sh = solidShader();  // T023：和主 pass 用同一个着色器（材质着色器的阴影 pass 也只写深度）
    sh.use();
    sh.set("uViewProj", f.viewProj);
    gfx::setShadowUniforms(sh, m_shadowU, true);  // 片元着色器直接返回，只写深度
    glEnable(GL_DEPTH_TEST);
    drawSolids(g, alpha, true);  // 汤是半透明的，不画进阴影图

    m_shadowU.on = true;
    m_shadowU.viewProj = f.viewProj;
    m_shadowU.texelWorld = f.texelWorld;
    m_shadowU.normalOffset = static_cast<float>(tu.f("boxview.shadow_normal_offset"));
    m_shadowU.biasDepth = static_cast<float>(tu.f("boxview.shadow_bias_mm") * 1e-3) / f.depthRange;
    m_shadowU.pcf = static_cast<float>(tu.f("boxview.shadow_pcf"));
}

// 从监看机位绕到脸部所在侧。沿实际视线退后到取景距离，投影箱口与箱底八角求最小视场。
gfx::Camera BoxScene::inspectionCamera(const BoxGeometry& g, glm::vec3 eye, float aspect, float u, float orbit, bool onboard) {
    const auto& t = core::Tuning::instance();
    gfx::Camera cam;
    const float h = .5f * g.innerHeight;
    const float w = .5f * g.innerWidth + g.wallThickness;
    const float oldY = g.bowlBottomY() + .5f * g.bowlDepth;
    const glm::vec3 aim(0, oldY, static_cast<float>(t.f("settle.box_shift_x")));
    // 限制在开口上方，避免车身倾斜、极端箱高或提前按键时相机进入箱壁。
    eye.y = std::max(eye.y, h + .15f);
    eye.x = std::clamp(eye.x, -.95f*w, -.32f*w);
    eye.z = std::clamp(eye.z, -.35f*w, .35f*w);
    const auto d = eye - aim;
    const float pitch = glm::mix(glm::radians(static_cast<float>(t.f(onboard ? "boxview.tail_pitch" : "boxview.cam_pitch"))),
                                 std::max(std::atan2(d.y, glm::length(glm::vec2(d.x,d.z))),
                                          glm::radians(static_cast<float>(t.f("settle.box_pitch")))), u);
    const float tailYaw = onboard ? glm::radians(static_cast<float>(t.f("boxview.tail_yaw"))) : 0.f;
    const float yaw = glm::mix(tailYaw, std::atan2(d.x, d.z) + glm::radians(orbit), u);
    const float dist = glm::mix(static_cast<float>(t.f(onboard ? "boxview.tail_dist" : "boxview.cam_dist")),
                                std::max(static_cast<float>(t.f("settle.box_dist")), h + 1.6f*w), u);
    cam.target = glm::mix(glm::vec3(0, onboard ? -.58f*h : oldY, 0), glm::vec3(0,.02f,aim.z), u);
    cam.eye = cam.target + dist * glm::vec3(std::cos(pitch)*std::sin(yaw), std::sin(pitch), std::cos(pitch)*std::cos(yaw));
    cam.nearZ = .02f;
    cam.farZ = 30.f;
    const auto view = cam.view();
    float extent = 0;
    for (float x : {-w,w}) for (float y : {-h,h}) for (float z : {-w,w}) {
        const auto q = view * glm::vec4(x,y,z,1);
        extent = std::max(extent, std::max(std::abs(q.y), std::abs(q.x)/aspect) / std::max(.01f,-q.z));
    }
    const float fit = glm::degrees(2.f * std::atan((onboard ? glm::mix(1.025f,1.06f,u) : 1.06f) * extent));
    const float baseFov = glm::mix(onboard ? 0.f : static_cast<float>(t.f("boxview.fov")),
                                    static_cast<float>(t.f("settle.box_fov")), u);
    cam.fovYDeg = onboard ? std::max(baseFov, fit) : glm::mix(baseFov, std::max(baseFov, fit), glm::smoothstep(0.f,.32f,u));
    return cam;
}

void BoxScene::renderTo(int x, int y, int w, int h, double alpha, const Surroundings* scene) {
    if (w <= 0 || h <= 0) return;
    if (!m_glTried) initGL();
    m_stainGL.apply(m_stain);  // 先把这段时间洒的汤画进湿痕纹理（会改变绑定的帧缓冲，所以在绑定 HDR 画布之前）
    if (flowOn() && !m_film.empty()) m_stainGL.uploadFlow(m_film);  // T025
    const auto& tu = core::Tuning::instance();
    const BoxGeometry g = readGeometry();

    if (matOn()) updateProcFoil();  // T023：程序化铝箔的参数在 F1 里改了就重新生成
    // T023：切到 CC0 素材时按需读图（铝箔那一套跟着 boxmat.foil_set 换）
    if (matOn() && tu.f("boxmat.source") > 0.5) {
        if (!m_cc0Loaded) {
            m_cc0Loaded = true;
            loadCc0(kPorcelain, "Porcelain001");
            loadCc0(kPaper, "Paper001");
        }
        const int set = tu.f("boxmat.foil_set") > 0.5 ? 1 : 0;
        if (set != m_foilSetLoaded) {
            m_foilSetLoaded = set;
            loadCc0(kFoil, set ? "Foil003" : "Foil002");
        }
    }

    // 碗的参数在面板里改了 → 重建网格（只在变化时发生）
    if (!m_bowl.valid() || g.bowlRadius != m_bowlBuiltFor.bowlRadius || g.bowlDepth != m_bowlBuiltFor.bowlDepth ||
        g.bowlThickness != m_bowlBuiltFor.bowlThickness || g.innerHeight != m_bowlBuiltFor.innerHeight) {
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        bowlMeshData(g, 48, 12, v, i);
        m_bowl.create(v, i);
        m_bowlBuiltFor = g;
    }

    // T021：先站在主光的位置画一遍深度（箱内阴影图），主 pass 的每个着色器拿自己去比（setBoxLights 里设参数）
    m_shadowU.on = false;
    if (tu.f("boxview.shadow_enabled") > 0.5 && m_lambert.loaded()) renderShadowMap(g, alpha);
    updateEnv(g);  // T020：箱内环境图（参数没变时什么都不做）

    // T019：画进 HDR 画布（清屏色是 sRGB，解码成线性），最后统一色调映射到右下格
    const glm::vec3 clear = gfx::srgbToLinear(toVec3(tu.color("boxview.clear")));
    const float ze = glm::smoothstep(0.f, 1.f, m_settleZoom);
    const float aspect = static_cast<float>(w) / h;
    m_camera = inspectionCamera(g, scene ? scene->eye : glm::vec3(-.15f,.56f,0), aspect, ze, m_settleOrbitDeg, scene != nullptr);
    const glm::mat4 vp = m_camera.proj(aspect) * m_camera.view();
    if (!m_post.begin(w, h, clear)) return;
    if (m_lambert.loaded()) {
        auto contents = [&] { drawInterior(vp, m_camera.eye, alpha, false, !scene, w, h); };
        if (scene) scene->draw(vp, m_camera.eye, contents);
        else contents();  // 独立 box 场景沿用原检查箱
    }
    m_post.resolveTo(x, y, w, h);
    drawWarningBorder(x, y, w, h, alpha);
}

// 同帧复用餐品、容器、液膜和湿痕，外景直接用汤面网格，避免二次执行屏幕空间滤波。
void BoxScene::drawCargo(const glm::mat4& vp, const glm::vec3& eye, double alpha) {
    if (m_lambert.loaded() && m_bowl.valid()) drawInterior(vp, eye, alpha, true, false, 0, 0);
}

void BoxScene::drawInterior(const glm::mat4& viewProj, const glm::vec3& eye, double alpha, bool external, bool walls, int w, int h) {
    const auto& tu = core::Tuning::instance();
    const auto g = readGeometry();
    const glm::vec3 clear = gfx::srgbToLinear(toVec3(tu.color("boxview.clear")));
    m_lambert.use();
    m_lambert.set("uViewProj", viewProj);
    setBoxLights(m_lambert, eye);
    m_lambert.set("uFogColor", clear);

    auto drawCube = [&](const glm::mat4& model, const glm::vec3& color) {
        m_lambert.set("uModel", model);
        m_lambert.set("uColor", color);
        m_cube.draw();
    };
    auto box = [&](const glm::vec3& c, const glm::vec3& s, const glm::vec3& color) {
        drawCube(glm::translate(glm::mat4(1.0f), c) * glm::scale(glm::mat4(1.0f), s), color);
    };

    glEnable(GL_DEPTH_TEST);
    // ---- 箱底和四壁（没有盖子） ----
    const float W = g.innerWidth, H = g.innerHeight, T = kWallThickness;
    const float hw = 0.5f * W, hh = 0.5f * H;
    // 实体箱壳自带底板，湿痕层高出 0.5 mm 避免共面闪烁，不穿到外壁。
    const float width = walls ? W + 2*T : W;
    const glm::vec3 floorCenter(0, -hh - .5f*T + (walls ? 0.f : .0005f), 0), floorSize(width,T,width);
    if (m_floorShader.loaded() && m_stainGL.texture()) {
        // 箱底（T008）：和 lambert 一样的光照，再按湿痕纹理变暗、变光滑
        m_floorShader.use();
        m_floorShader.set("uViewProj", viewProj);
        m_floorShader.set("uModel", glm::translate(glm::mat4(1.0f), floorCenter) * glm::scale(glm::mat4(1.0f), floorSize));
        m_floorShader.set("uColor", kFloorColor);
        setBoxLights(m_floorShader, eye);
        m_floorShader.set("uSoupColor", toVec3(tu.color("soup.color")));
        m_floorShader.set("uHalfWidth", static_cast<float>(m_stain.halfWidth()));
        m_floorShader.set("uSaturate", static_cast<float>(tu.f("stain.saturate_mm")));
        m_floorShader.set("uDarken", static_cast<float>(tu.f("stain.darken")));
        m_floorShader.set("uTint", static_cast<float>(tu.f("stain.tint")));
        m_floorShader.set("uWetRough", static_cast<float>(tu.f("stain.wet_rough")));
        // T025 A：液膜着色，汤色、清澈度、散射和碗里的 SSFR 用同一组参数
        m_floorShader.set("uShade", tu.f("stain.shade") > 0.5 ? 1.0f : 0.0f);
        m_floorShader.set("uClarity", static_cast<float>(tu.f("soup.clarity_mm") * 1e-3));
        m_floorShader.set("uScatter", static_cast<float>(tu.f("splash.ssfr_scatter")));
        m_floorShader.set("uFilmRough", static_cast<float>(tu.f("stain.film_rough")));
        m_floorShader.set("uEdgeMm", static_cast<float>(tu.f("stain.edge_mm")));
        m_floorShader.set("uResidue", static_cast<float>(tu.f("stain.residue")));
        m_floorShader.set("uFlatten", static_cast<float>(tu.f("stain.film_flatten")));
        // T023：箱底铺铝箔，湿痕是盖在铝箔上的一层汤膜
        const bool foil = matOn();
        m_floorShader.set("uFoil", foil ? 1.0f : 0.0f);
        if (foil) {
            bindMaterial(m_floorShader, kFoil);
            m_floorShader.set("uFoilColor", toVec3(tu.color("boxmat.foil_color")));
            m_floorShader.set("uWetCover", static_cast<float>(tu.f("boxmat.wet_cover")));
        }
        glBindTextureUnit(0, m_stainGL.texture());
        // T025：流动开着时，液膜厚度改读流动网格（单元 4）
        const bool flow = flowOn() && !m_film.empty() && m_stainGL.flowTexture();
        m_floorShader.set("uFlowOn", flow ? 1.0f : 0.0f);
        if (flow) glBindTextureUnit(4, m_stainGL.flowTexture());
        m_cube.draw();
        m_lambert.use();
    } else {
        box(floorCenter, floorSize, kFloorColor);
    }
    // 左右前三面箱壁、碗、纸盒、薯条（T021：和阴影 pass 共用）。T023：材质开着时换成 box_mat，同样设好相机和灯光
    if (matOn()) {
        m_matShader.use();
        m_matShader.set("uViewProj", viewProj);
        setBoxLights(m_matShader, eye);
        m_matShader.set("uFogColor", clear);
    }
    drawSolids(g, alpha, false, walls);
    m_lambert.use();

    bool fluidDrawn = false;
    const bool soupIn = (m_items & kFoodSoup) != 0;
    if (!external && tu.f("splash.ssfr") > 0.5 && useShallowWater() && (soupIn || m_splash.alive() > 0)) {
        if (soupIn) {
            buildSoupSurface(m_swe, &m_swePrev, alpha, g.bowlBottomY(), tu.f("soup.thin_depth"), m_soupVerts);
            m_soupMesh.upload(m_swe.n(), m_soupVerts);
        }
        fluidDrawn = m_fluidSurface.render(m_splash, splashWorld(), alpha, m_camera.view(),
            m_camera.proj(static_cast<float>(w) / static_cast<float>(h)), w, h,
            static_cast<float>(tu.f("soup.clarity_mm") * 1e-3), toVec3(tu.color("soup.color")),
            static_cast<float>(tu.f("splash.roughness")), static_cast<float>(tu.f("splash.ssfr_radius")),
            static_cast<int>(std::lround(tu.f("splash.ssfr_iterations"))),
            static_cast<float>(tu.f("splash.ssfr_filter_mm") * 1e-3),
            [&](gfx::Shader& sh) {
                if (soupIn) {
                    sh.set("uRimRadius", g.bowlRadius + g.bowlThickness);
                    m_soupMesh.draw();
                }
            },
            [&](gfx::Shader& sh) {
                setBoxLights(sh, eye);
                sh.set("uScatter", static_cast<float>(tu.f("splash.ssfr_scatter")));
                sh.set("uRefract", static_cast<float>(tu.f("splash.ssfr_refract")));
                sh.set("uRefractMax", static_cast<float>(tu.f("splash.ssfr_refract_max_mm") * 1e-3));
            });
        m_lambert.use();
    }
    if (!fluidDrawn) {
    // ---- 液膜（T022，D086）：碗沿翻出去的一整张汤膜，实心、双面 ----
    if (m_splashGL.uploadSheet(m_splash, readSplashParams(), alpha) > 0) {
        gfx::Shader& sh = m_splashGL.sheetShader();
        sh.use();
        sh.set("uViewProj", viewProj);
        setBoxLights(sh, eye);
        sh.set("uRoughness", static_cast<float>(tu.f("splash.roughness")));
        sh.set("uColor", toVec3(tu.color("soup.color")));
        m_splashGL.drawSheet();
        m_lambert.use();
    }
    // ---- 飞溅的液团、液滴（T022）：实心的（圆外 discard），写深度，所以跟在不透明物体后面、半透明的汤面之前画 ----
    if (m_splashGL.upload(m_splash, alpha, static_cast<float>(tu.f("splash.radius_scale"))) > 0) {
        gfx::Shader& sh = m_splashGL.shader();
        sh.use();
        sh.set("uViewProj", viewProj);
        setBoxLights(sh, eye);
        sh.set("uRoughness", static_cast<float>(tu.f("splash.roughness")));  // setBoxLights 设的是箱壁的粗糙度，这里换成水珠的
        sh.set("uColor", toVec3(tu.color("soup.color")));
        sh.set("uStretch", static_cast<float>(tu.f("splash.stretch_s")));
        sh.set("uElong", static_cast<float>(tu.f("splash.blob_elong")));
        sh.set("uWobble", static_cast<float>(tu.f("splash.blob_wobble")));
        sh.set("uSigmaRho", static_cast<float>(tu.f("splash.surface_tension") / Splash::kDensity));
        m_splashGL.draw();
        m_lambert.use();
    }

    // ---- 汤面（T005）：单位圆盘 → 交线圆上的平面，用一个仿射矩阵完成 ----
    //   交线圆（水平投影）圆心 c = m/(2a)、半径 ρ；平面 y = 碗底 + m·(x,z) + c₀。
    //   单位圆盘上的点 (u, 0, w) ↦ (cₓ + ρu,  碗底 + 高(c) + ρ(mₓu + m_z w),  c_z + ρw)
    //   矩阵各列：x 列 (ρ, ρmₓ, 0)，z 列 (0, ρm_z, ρ)，y 列取 (0,1,0)；
    //   着色器里法线乘的是逆转置，(0,1,0) 自动变成汤面的真实法线 ∝ (−mₓ, 1, −m_z)。
    if (!soupIn) {
        // T026：汤连碗送走了，不画汤面（空中还没落地的液滴上面照常画）
    } else if (useShallowWater() && m_soupShader.loaded()) {
        // ---- 汤面 v1（T006）：高度场网格。每帧由水深重算顶点（位置、法线、水深）并重传到显存 ----
        //   顶点已经在箱子坐标系里，不需要模型矩阵。碗已经画好并写了深度，
        //   所以汤面沉到碗壁以下的部分会被深度测试挡掉，水线自然落在汤面与碗壁相交的地方。
        buildSoupSurface(m_swe, &m_swePrev, alpha, g.bowlBottomY(), tu.f("soup.thin_depth"), m_soupVerts);
        m_soupMesh.upload(m_swe.n(), m_soupVerts);
        m_soupShader.use();
        m_soupShader.set("uViewProj", viewProj);
        setBoxLights(m_soupShader, eye);
        m_soupShader.set("uColor", toVec3(tu.color("soup.color")));
        m_soupShader.set("uAlpha", static_cast<float>(tu.f("soup.alpha")));
        m_soupShader.set("uClarity", static_cast<float>(tu.f("soup.clarity_mm") * 1e-3));  // mm → m
        m_soupShader.set("uDeepDarken", static_cast<float>(tu.f("soup.deep_darken")));
        m_soupShader.set("uRippleShade", static_cast<float>(tu.f("soup.ripple_shade")));
        m_soupShader.set("uMeniscus", static_cast<float>(tu.f("soup.meniscus")));
        m_soupShader.set("uMeniscusDepth", static_cast<float>(tu.f("soup.meniscus_mm") * 1e-3));
        m_soupShader.set("uRimRadius", g.bowlRadius + g.bowlThickness);
        m_soupShader.set("uBowlCenter", glm::vec2(0.0f));
        m_soupShader.set("uSpecular", static_cast<float>(tu.f("soup.specular")));
        m_soupShader.set("uShininess", static_cast<float>(tu.f("soup.shininess")));
        // 倒影（修订 2）：汤面反射的是保温箱的内部。着色器要知道箱口在哪：
        // 箱子坐标系的原点在箱子中心，箱口是 y = 内高/2 平面上边长为内宽的正方形
        m_soupShader.set("uReflectSky", static_cast<float>(tu.f("soup.reflect_sky")));
        m_soupShader.set("uReflectWall", static_cast<float>(tu.f("soup.reflect_wall")));
        m_soupShader.set("uReflectSoft", static_cast<float>(tu.f("soup.reflect_soft_mm") * 1e-3));
        m_soupShader.set("uBoxHalf", 0.5f * g.innerWidth);
        m_soupShader.set("uBoxTop", 0.5f * g.innerHeight);
        // 半透明（预乘 alpha）：结果 = 着色器输出的颜色 + (1−α)·已有颜色。
        // 着色器输出的颜色 = 汤色×α + 反射：α 逐像素随水深变（浅处透明），反射不随 α 变淡。
        // 颜色缓冲的 alpha 通道保持不变（ZERO, ONE），免得影响之后把 FBO 贴到窗口
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        m_soupMesh.draw();
        glDisable(GL_BLEND);
        m_lambert.use();  // 后面的后壁和箭头继续用 lambert
    } else {
        const BowlShape b = readBowlShape();
        Soup::State s = m_soup.state();
        const double t = alpha;
        s.slope = glm::mix(m_soupPrev.slope, s.slope, t);
        s.d = m_soupPrev.d + (s.d - m_soupPrev.d) * t;
        const float rho = static_cast<float>(Soup::footprintRadius(s, b));
        if (rho > 1e-4f) {
            const glm::dvec2 c = Soup::footprintCenter(s, b);
            const float yc = g.bowlBottomY() + static_cast<float>(Soup::surfaceHeightAt(s, b, c));
            const float mx = static_cast<float>(s.slope.x), mz = static_cast<float>(s.slope.y);
            glm::mat4 model(1.0f);
            model[0] = glm::vec4(rho, rho * mx, 0.0f, 0.0f);
            model[1] = glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);
            model[2] = glm::vec4(0.0f, rho * mz, rho, 0.0f);
            model[3] = glm::vec4(static_cast<float>(c.x), yc, static_cast<float>(c.y), 1.0f);
            const float soupAlpha = static_cast<float>(tu.f("soup.alpha"));
            glEnable(GL_BLEND);
            glBlendColor(0.0f, 0.0f, 0.0f, soupAlpha);
            glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
            m_lambert.set("uModel", model);
            m_lambert.set("uColor", toVec3(tu.color("soup.color")));
            m_disc.draw();
            glDisable(GL_BLEND);
        }
    }

    }  // 旧液体画法：SSFR 关闭或资源不可用时回退
    if (external) {
        glDisable(GL_DEPTH_TEST);
        return;
    }
    const float ze = glm::smoothstep(0.f, 1.f, m_settleZoom);
    // ---- 后壁（靠相机的那面）：半透明，不挡视线 ----
    //   透明物体要在所有不透明物体**之后**画：混合公式 结果 = α·新颜色 + (1−α)·已有颜色，
    //   「已有颜色」必须是它后面的东西（碗、箱底）已经画好的结果。
    //   不透明度用常量混合（glBlendColor）给出，不用改 lambert 着色器。
    //   关掉深度写入：它不应挡住之后画的东西（目前只有箭头，箭头本来就不做深度测试）。
    const float nearAlpha = static_cast<float>(tu.f("boxview.near_wall_alpha")) + (1.f - static_cast<float>(tu.f("boxview.near_wall_alpha"))) * glm::smoothstep(.18f, .56f, ze);
    if (walls && nearAlpha > 0.0f) {
        const bool blend = nearAlpha < 1.0f;
        if (blend) {
            glEnable(GL_BLEND);
            glBlendColor(0.0f, 0.0f, 0.0f, nearAlpha);
            glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
            glDepthMask(GL_FALSE);
        }
        // T023：这面墙不换铝箔，仍是纯色。它是半透明的「剖面」，叠在整个画面上面；
        //   换成铝箔的话，褶皱的高光会像一层划痕玻璃一样盖在碗和汤上（试过，out/t023/dbg.png）
        box({0.0f, 0.0f, hw + 0.5f * T}, {W, H, T}, kWallColor);
        if (blend) {
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }

    // ---- 箭头：始终画在最上层（关深度测试），不被碗挡住 ----
    //   灰：静止时的重力 (0,-9.81,0)；橙红：当前的等效重力 g_eff（插值后）
    //   加速 → 箭头向后（朝相机、画面下方）倒；左转（箱子不倾斜时）→ 箭头向右倒
    glDisable(GL_DEPTH_TEST);
    const glm::vec3 origin(0.0f, g.bowlBottomY() + g.bowlDepth + static_cast<float>(tu.f("boxview.arrow_height")), 0.0f);
    const float len0 = static_cast<float>(tu.f("boxview.arrow_len"));
    auto arrow = [&](const glm::vec3& vec, const glm::vec3& color, float width) {
        const float mag = glm::length(vec);
        if (mag < 1e-4f) return;
        const glm::vec3 dir = vec / mag;
        const float len = len0 * mag / kG;
        // 把单位立方体的 +y 轴转到 dir 方向（四元数「从 a 转到 b」）
        const glm::mat4 rot = glm::toMat4(glm::rotation(glm::vec3(0.0f, 1.0f, 0.0f), dir));
        const glm::mat4 at = glm::translate(glm::mat4(1.0f), origin) * rot;
        const float headLen = std::min(0.3f * len, 2.5f * width);
        drawCube(at * glm::translate(glm::mat4(1.0f), {0.0f, 0.5f * (len - headLen), 0.0f}) *
                     glm::scale(glm::mat4(1.0f), {width, len - headLen, width}),
                 color);
        drawCube(at * glm::translate(glm::mat4(1.0f), {0.0f, len - 0.5f * headLen, 0.0f}) *
                     glm::scale(glm::mat4(1.0f), {2.2f * width, headLen, 2.2f * width}),
                 color);
    };
    // 结算放大展示时隐藏骑行加速度箭头，免得碗拿走后箱底正中一根小红棍出戏
    if (tu.f("boxview.show_arrow") > 0.5 && m_settleZoom < 0.1f) {
        arrow({0.0f, -kG, 0.0f}, kRefColor, 0.006f);
        arrow(glm::mix(m_geffPrev, m_geffCurr, static_cast<float>(alpha)), kGeffColor, 0.009f);
    }
}

}  // namespace box
