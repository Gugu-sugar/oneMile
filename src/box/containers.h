#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "gfx/bspline.h"
#include "gfx/mesh.h"

namespace box {

// 箱内容器（T024，box.layout = 1）：B 样条薯条桶 + 可乐杯、塑料盒、小盘子。纯 CPU、无 GL，可以单元测试。
// 算法说明见 docs/algorithms/bspline-containers.md。全部在箱子坐标系里（x 右、y 上、z 后，原点在箱子中心）。

// ---- 竖直的锥台实体：可乐杯、塑料盒、盘子的碰撞外形（第一版容器固定不动、不会倒）----
// 剖面是 (ρ, y) 平面里的梯形 {0 ≤ ρ ≤ r(y), y0 ≤ y ≤ y1}，r(y) 从底半径 r0 线性变到顶半径 r1。
// 点到它的有符号距离 = 剖面里点到梯形的距离（旋转体关于竖轴对称，三维距离就是剖面里的二维距离）
struct Frustum {
    double cx = 0.0, cz = 0.0;  // 竖轴位置
    double y0 = 0.0, y1 = 0.0;  // 底、顶
    double r0 = 0.0, r1 = 0.0;  // 底半径、顶半径
    double radiusAt(double y) const;
    bool contains(const glm::dvec3& p) const;
    // 外正内负；q 是表面最近点，n 是朝外的单位法线（和 signedDistanceAabb 同一约定）
    double distance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const;
};

// ---- 薯条桶 ----
struct BucketParams {
    double cx = 0.143, cz = 0.160;  // 桶底中心（箱子坐标）
    double yawDeg = 180.0;          // 绕竖轴转多少度：0 = 低口朝车头（-z），180 = 低口朝相机（+z，人定，D091 修订）
    double floorY = -0.19;          // 箱底
    double bottomW = 0.074, bottomD = 0.046;  // 桶底外沿的宽（左右）、深（前后）m
    double topW = 0.104, topD = 0.066;        // 背面最高处那个高度上的宽、深 m（侧壁是直的，按高度线性放大）
    double backH = 0.11, frontH = 0.075;      // 背面、正面（低口）的高 m
    double wall = 0.003;                      // 纸板厚 m
    double squareBottom = 1.0, squareTop = 0.75;  // 截面「方」的程度：控制多边形四个角往外放多少（1 = 圆角矩形，小 = 更像椭圆）
    bool operator==(const BucketParams&) const = default;
};

class FryBucket {
public:
    static constexpr int kCols = 8;   // 绕一圈的控制点数（周期 B 样条）
    static constexpr int kRows = 5;   // 沿高度的控制点层数（夹紧 B 样条：两段，有一个内部节点）
    static constexpr int kTableY = 64, kTableT = 256;  // 柱坐标半径表的分辨率（高度 × 方向）

    FryBucket() : FryBucket(BucketParams{}) {}
    explicit FryBucket(const BucketParams& p);
    const BucketParams& params() const { return m_p; }

    // ---- 曲面（本体坐标：原点在桶底中心，y 上，低口朝 -z）----
    const std::vector<glm::dvec3>& controlNet() const { return m_ctrl; }  // ctrl[j·kCols + i]
    const gfx::KnotVector& knotsU() const { return m_ku; }
    const gfx::KnotVector& knotsV() const { return m_kv; }
    gfx::SurfacePoint surface(double u, double v) const { return gfx::evalSurface(m_ku, m_kv, m_ctrl, u, v); }
    // 朝外的单位法线（∂S/∂v × ∂S/∂u：控制点按逆时针（从上往下看是 +x → +z）排，这个顺序朝外）
    glm::dvec3 outwardNormal(double u, double v) const;
    double heightAtV(double v) const;  // 曲面上 y 只和 v 有关（同一层控制点 y 相同 + 基函数单位分解）
    double vAtHeight(double y) const;  // 反过来：二分（y(v) 单调）
    double rimHeightAtU(double u) const;  // 桶沿高度：周期 B 样条曲线 h(u)，控制值前低后高
    bool starShaped() const { return m_star; }  // 每个截面从中轴看出去只穿过一次（半径表成立的前提）

    // ---- 柱坐标半径表（本体坐标）：外壁在高度 y、方向 θ 上离中轴多远；桶沿在方向 θ 上多高 ----
    double radius(double theta, double y) const;
    double rimHeight(double theta) const;

    // ---- 碰撞和判定（箱子坐标）----
    glm::dvec3 toLocal(const glm::dvec3& p) const;
    glm::dvec3 toBox(const glm::dvec3& local) const;
    glm::dvec3 dirToBox(const glm::dvec3& d) const;
    // 到外壁曲面（不裁剪，向上向下无限延伸）的有符号距离：外正内负。一阶近似 d ≈ f/|∇f|，f = ρ − r(θ, y)
    double outerDistance(const glm::dvec3& p, glm::dvec3& n) const;
    // 桶壁（厚 wall 的纸板壳，桶沿以上裁掉）、桶底（厚 wall 的底板）：两个静态碰撞体
    double wallDistance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const;
    double bottomDistance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const;
    bool inOutline(const glm::dvec3& p) const;  // 薯条「在桶里」：水平位置在它那个高度（高过桶沿按桶沿）的截面里
    bool inCavity(const glm::dvec3& p) const;   // 液滴在桶的内腔里（内壁以内、桶底以上、桶沿以下）
    double floorTopY() const { return m_p.floorY + m_p.wall; }  // 桶底上表面（箱子坐标）
    double maxRadius() const { return m_maxR; }  // 外壁离中轴最远多少（粗检测用）
    double height() const { return m_p.backH; }

    // 网格（箱子坐标）：外壁 + 内壁 + 桶沿 + 底（外底面、内底面）。segU 绕一圈分几段，segV 高度方向分几段
    void meshData(std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx, int segU = 96, int segV = 24) const;

private:
    double vTopAtU(double u) const { return vAtHeight(rimHeightAtU(u)); }
    double tableR(int iy, int it) const { return m_r[static_cast<size_t>(iy * kTableT + ((it % kTableT) + kTableT) % kTableT)]; }
    void radiusGrad(double theta, double y, double& r, double& rTheta, double& rY) const;
    void rimGrad(double theta, double& h, double& hTheta) const;

    BucketParams m_p;
    gfx::KnotVector m_ku, m_kv;
    std::vector<glm::dvec3> m_ctrl;
    std::vector<glm::dvec3> m_rimCtrl;  // 桶沿高度的控制值（存在 x 分量里）
    std::vector<double> m_r;            // kTableY × kTableT
    std::vector<double> m_rim;          // kTableT
    double m_maxR = 0.0;
    bool m_star = true;
    double m_cos = 1.0, m_sin = 0.0;    // 绕竖轴的旋转
};

// ---- 三种容器（都是 B 样条剖面曲线绕竖轴转出来的旋转体）----
struct CupParams {   // 带盖和吸管的可乐杯（左后）
    double cx = -0.150, cz = 0.150;
    double r0 = 0.030, r1 = 0.0425, h = 0.12;  // 杯底半径、杯口半径、杯身高 m
    double lidH = 0.012;                        // 拱顶盖高出杯口多少 m
    double strawR = 0.003, strawLen = 0.16, strawTiltDeg = 12.0, strawOffset = 0.015;  // 吸管：半径、长、倾角、离杯心多远
    bool operator==(const CupParams&) const = default;
};
struct TubParams {   // 外卖圆形酸辣粉碗（右前，T026 修订）：上宽下窄的圆碗 + 白色塑料盖
    double cx = 0.138, cz = -0.138;
    double r0 = 0.038, r = 0.058, h = 0.062, lidH = 0.007;  // 碗底半径、碗口半径、碗身高、盖高 m
    bool operator==(const TubParams&) const = default;
};
struct PlateParams {  // 小盘子（左前）
    double cx = -0.135, cz = -0.135;
    double r = 0.060, footR = 0.040, h = 0.018;
    bool operator==(const PlateParams&) const = default;
};
struct ContainerParams {
    double floorY = -0.19;
    BucketParams bucket;
    CupParams cup;
    TubParams tub;
    PlateParams plate;
    bool operator==(const ContainerParams&) const = default;
    // 三个锥台碰撞体：[0] 可乐杯（连盖）、[1] 塑料盒（连盖）、[2] 盘子
    std::vector<Frustum> solids() const;
};

// 剖面曲线：(ρ, y) 平面里的一串折线拐点，变成两端夹紧的三次 B 样条的控制点（存在 x、y 分量里）。
// 每个拐角 C 前后各加一个离它 fillet 的点（C − f·入边方向、C、C + f·出边方向）：同一条边上的四个控制点共线，
// B 样条在那里就是直线（凸包性质）；只在拐角附近拐一个半径约 f/3 的小圆弧。
// 不用「重复三次控制点」做尖角：那样曲线过拐角时导数为 0，法线算不出来
struct ProfilePoint {
    double rho = 0.0, y = 0.0, fillet = 0.0;
};
std::vector<glm::dvec3> profileControls(const std::vector<ProfilePoint>& pts);
// 把剖面绕竖轴转一圈：(cx, y0, cz) 是轴底；samples 沿剖面采样，segs 绕一圈的段数。法线 = 剖面切向右手边那一侧
void revolveMesh(const std::vector<glm::dvec3>& profileCtrl, const glm::dvec3& axisBase, int samples, int segs,
                 std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx);

struct MeshData {
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> i;
};
MeshData cupBodyMesh(const CupParams& p, double floorY);
MeshData cupLidMesh(const CupParams& p, double floorY);
MeshData strawMesh(const CupParams& p, double floorY);
MeshData tubBodyMesh(const TubParams& p, double floorY);
MeshData tubLidMesh(const TubParams& p, double floorY);
MeshData plateMesh(const PlateParams& p, double floorY);
// 剖面的控制点（单元测试和学习报告用）
std::vector<glm::dvec3> cupBodyProfile(const CupParams& p);
std::vector<glm::dvec3> plateProfile(const PlateParams& p);
// T026：盘子的碰撞剖面（煎饺用）：(ρ, 离箱底的高度) 平面里的多边形，和 plateProfile 的拐点对应（圆角不要）。
// 第一条边在轴上；盘心（煎饺躺的地方）高 plateWellY
std::vector<glm::dvec2> plateSection(const PlateParams& p);
double plateWellY(const PlateParams& p);

}  // namespace box
