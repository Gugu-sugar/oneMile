#include "box/containers.h"

#include <algorithm>
#include <cmath>

namespace box {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double lerp(double a, double b, double s) { return a + (b - a) * s; }

// 两个有符号距离（外正内负）取交集 max(a, b)。两个都在外面时最近点在两个面的交线（棱）上，
// 真正的距离是 √(a² + b²)，法线取两边按距离加权（棱上是圆角）；否则就是较大的那个
double intersectSdf(double a, const glm::dvec3& na, double b, const glm::dvec3& nb, glm::dvec3& n) {
    if (a > 0.0 && b > 0.0) {
        const double d = std::sqrt(a * a + b * b);
        const glm::dvec3 m = a * na + b * nb;
        const double len = glm::length(m);
        n = len > 1e-12 ? m / len : na;
        return d;
    }
    if (a >= b) {
        n = na;
        return a;
    }
    n = nb;
    return b;
}

// 二维：点到线段的最近点
glm::dvec2 closestOnSegment(const glm::dvec2& p, const glm::dvec2& a, const glm::dvec2& b) {
    const glm::dvec2 d = b - a;
    const double len2 = glm::dot(d, d);
    const double t = len2 > 0.0 ? std::clamp(glm::dot(p - a, d) / len2, 0.0, 1.0) : 0.0;
    return a + d * t;
}

// 一圈 (θ, 值) 采样（θ 已展开成单调递增、跨度 2π）重采样到 [−π, π) 的均匀表
bool resampleByAngle(const std::vector<double>& theta, const std::vector<double>& val, int n, double* out) {
    const size_t m = theta.size();
    for (size_t k = 1; k < m; ++k)
        if (theta[k] <= theta[k - 1]) return false;
    if (theta.back() - theta.front() >= kTwoPi) return false;
    for (int it = 0; it < n; ++it) {
        double t = -kPi + kTwoPi * it / n;
        while (t < theta.front()) t += kTwoPi;
        while (t >= theta.front() + kTwoPi) t -= kTwoPi;
        // 找 theta[k] ≤ t < theta[k+1]；最后一段连回第一个点（+2π）
        const auto itUp = std::upper_bound(theta.begin(), theta.end(), t);
        const size_t k = static_cast<size_t>(itUp - theta.begin()) - 1;
        const double t0 = theta[k], v0 = val[k];
        const double t1 = k + 1 < m ? theta[k + 1] : theta[0] + kTwoPi;
        const double v1 = k + 1 < m ? val[k + 1] : val[0];
        out[it] = lerp(v0, v1, (t - t0) / (t1 - t0));
    }
    return true;
}

}  // namespace

// ============================== 锥台 ==============================

double Frustum::radiusAt(double y) const {
    const double s = y1 > y0 ? std::clamp((y - y0) / (y1 - y0), 0.0, 1.0) : 0.0;
    return lerp(r0, r1, s);
}

bool Frustum::contains(const glm::dvec3& p) const {
    if (p.y < y0 || p.y > y1) return false;
    return std::hypot(p.x - cx, p.z - cz) < radiusAt(p.y);
}

double Frustum::distance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const {
    // 剖面平面：ρ 轴是从竖轴指向 p 的水平方向
    const glm::dvec2 rel(p.x - cx, p.z - cz);
    const double rho = glm::length(rel);
    const glm::dvec2 er = rho > 1e-12 ? rel / rho : glm::dvec2(1.0, 0.0);
    const glm::dvec2 pp(rho, p.y);
    // 梯形的三条边（贴着竖轴的那条不算：ρ ≥ 0 的点不会离它最近）
    const glm::dvec2 b0(0.0, y0), b1(r0, y0), t1(r1, y1), t0(0.0, y1);
    const glm::dvec2 c[3] = {closestOnSegment(pp, b0, b1), closestOnSegment(pp, b1, t1), closestOnSegment(pp, t1, t0)};
    int best = 0;
    double bestD = glm::length(pp - c[0]);
    for (int k = 1; k < 3; ++k) {
        const double d = glm::length(pp - c[k]);
        if (d < bestD) {
            bestD = d;
            best = k;
        }
    }
    const bool inside = p.y > y0 && p.y < y1 && rho < radiusAt(p.y);
    glm::dvec2 n2;
    if (bestD > 1e-12) {
        n2 = (pp - c[best]) / bestD;
        if (inside) n2 = -n2;
    } else {  // 正好在表面上：用那条边的外法线
        const glm::dvec2 side = t1 - b1;
        n2 = best == 0 ? glm::dvec2(0.0, -1.0) : best == 2 ? glm::dvec2(0.0, 1.0)
                                                           : glm::normalize(glm::dvec2(side.y, -side.x));
    }
    q = {cx + er.x * c[best].x, c[best].y, cz + er.y * c[best].x};
    n = {er.x * n2.x, n2.y, er.y * n2.x};
    return inside ? -bestD : bestD;
}

// ============================== 薯条桶 ==============================

FryBucket::FryBucket(const BucketParams& p) : m_p(p) {
    m_ku = gfx::KnotVector::periodic(kCols, 3);
    m_kv = gfx::KnotVector::clamped(kRows, 3);
    m_cos = std::cos(glm::radians(p.yawDeg));
    m_sin = std::sin(glm::radians(p.yawDeg));

    // ---- 控制网格：每层 8 个点围成一圈（逆时针：+x → +z → −x → −z），同一层 y 相同 ----
    // 方向：轴上 4 个（±x、±z）+ 四个角 (±k, ±k)。k = 1 是圆角矩形，k 越小越像椭圆。
    // 周期三次 B 样条在「轴上那个控制点」处的值 = (P前 + 4P + P后)/6，x 只到 a·(4 + 2k)/6；
    // 整圈乘 6/(4 + 2k)，让截面在 ±x、±z 方向上正好是给定的半宽 a、半深 b
    const double H = p.backH;
    static const double kDir[kCols][2] = {{1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};
    m_ctrl.resize(static_cast<size_t>(kCols * kRows));
    for (int j = 0; j < kRows; ++j) {
        const double s = static_cast<double>(j) / (kRows - 1);
        const double y = H * s;
        const double a = 0.5 * lerp(p.bottomW, p.topW, s), b = 0.5 * lerp(p.bottomD, p.topD, s);
        const double k = lerp(p.squareBottom, p.squareTop, s);
        const double scale = 6.0 / (4.0 + 2.0 * k);
        for (int i = 0; i < kCols; ++i) {
            const bool diag = kDir[i][0] != 0.0 && kDir[i][1] != 0.0;
            const double f = diag ? k : 1.0;
            m_ctrl[static_cast<size_t>(j * kCols + i)] = {kDir[i][0] * f * a * scale, y, kDir[i][1] * f * b * scale};
        }
    }
    // ---- 桶沿高度：同一组 u 上的周期 B 样条 h(u)，控制值后面（+z）三个高、前面（−z）三个低、两侧取中间。
    // 连着三个控制值相同时，中间那个位置上曲线正好等于它：背面最高处 = backH，正面最低处 = frontH ----
    const double mid = 0.5 * (p.backH + p.frontH);
    const double hs[kCols] = {mid, p.backH, p.backH, p.backH, mid, p.frontH, p.frontH, p.frontH};
    for (double h : hs) m_rimCtrl.push_back({h, 0.0, 0.0});

    // ---- 柱坐标半径表：每个高度的截面曲线密采样，换成极坐标，重采样到均匀的 θ ----
    constexpr int kSamples = 512;
    m_r.assign(static_cast<size_t>(kTableY * kTableT), 0.0);
    std::vector<double> th(kSamples), rho(kSamples);
    for (int iy = 0; iy < kTableY; ++iy) {
        const double v = vAtHeight(H * iy / (kTableY - 1));
        for (int k = 0; k < kSamples; ++k) {
            const glm::dvec3 q = surface(static_cast<double>(k) / kSamples, v).p;
            double t = std::atan2(q.z, q.x);
            if (k > 0)
                while (t <= th[static_cast<size_t>(k - 1)] - kPi) t += kTwoPi;
            th[static_cast<size_t>(k)] = t;
            rho[static_cast<size_t>(k)] = std::hypot(q.x, q.z);
        }
        if (!resampleByAngle(th, rho, kTableT, &m_r[static_cast<size_t>(iy * kTableT)])) m_star = false;
    }
    for (double r : m_r) m_maxR = std::max(m_maxR, r);
    // 桶沿：桶沿上的点 R(u) = S(u, v_top(u))，按它的方向重采样高度
    m_rim.assign(static_cast<size_t>(kTableT), 0.0);
    std::vector<double> hv(kSamples);
    for (int k = 0; k < kSamples; ++k) {
        const double u = static_cast<double>(k) / kSamples;
        const double h = rimHeightAtU(u);
        const glm::dvec3 q = surface(u, vAtHeight(h)).p;
        double t = std::atan2(q.z, q.x);
        if (k > 0)
            while (t <= th[static_cast<size_t>(k - 1)] - kPi) t += kTwoPi;
        th[static_cast<size_t>(k)] = t;
        hv[static_cast<size_t>(k)] = h;
    }
    if (!resampleByAngle(th, hv, kTableT, m_rim.data())) m_star = false;
}

glm::dvec3 FryBucket::outwardNormal(double u, double v) const {
    const gfx::SurfacePoint s = surface(u, v);
    const glm::dvec3 n = glm::cross(s.sv, s.su);
    const double len = glm::length(n);
    return len > 1e-300 ? n / len : glm::dvec3(0.0);
}

double FryBucket::heightAtV(double v) const {
    // 同一层控制点 y 相同：S(u, v).y = Σⱼ Nⱼ(v)·yⱼ·Σᵢ Nᵢ(u) = Σⱼ Nⱼ(v)·yⱼ
    double N[3][4];
    const int span = m_kv.spanOf(v);
    m_kv.basis(span, std::clamp(v, 0.0, 1.0), N);
    double y = 0.0;
    for (int j = 0; j <= 3; ++j) y += N[0][j] * m_ctrl[static_cast<size_t>(m_kv.ctrlIndex(span, j) * kCols)].y;
    return y;
}

double FryBucket::vAtHeight(double y) const {
    // y(v) 单调递增（控制值递增，B 样条「变差缩减」：曲线的起伏不比控制多边形多），二分 50 次到 1e-15
    double lo = 0.0, hi = 1.0;
    if (y <= heightAtV(0.0)) return 0.0;
    if (y >= heightAtV(1.0)) return 1.0;
    for (int i = 0; i < 50; ++i) {
        const double mid = 0.5 * (lo + hi);
        (heightAtV(mid) < y ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

double FryBucket::rimHeightAtU(double u) const { return gfx::evalCurve(m_ku, m_rimCtrl, u).p.x; }

double FryBucket::radius(double theta, double y) const {
    const double ty = std::clamp(y / m_p.backH, 0.0, 1.0) * (kTableY - 1);
    const int iy = std::min(static_cast<int>(ty), kTableY - 2);
    const double fy = ty - iy;
    const double tt = (theta + kPi) / kTwoPi * kTableT;
    const double fl = std::floor(tt);
    const int it = static_cast<int>(fl);
    const double ft = tt - fl;
    const double r0 = lerp(tableR(iy, it), tableR(iy, it + 1), ft);
    const double r1 = lerp(tableR(iy + 1, it), tableR(iy + 1, it + 1), ft);
    return lerp(r0, r1, fy);
}

double FryBucket::rimHeight(double theta) const {
    const double tt = (theta + kPi) / kTwoPi * kTableT;
    const double fl = std::floor(tt);
    const int it = static_cast<int>(fl);
    const auto at = [&](int k) { return m_rim[static_cast<size_t>(((k % kTableT) + kTableT) % kTableT)]; };
    return lerp(at(it), at(it + 1), tt - fl);
}

void FryBucket::radiusGrad(double theta, double y, double& r, double& rTheta, double& rY) const {
    const double dt = kTwoPi / kTableT, dy = m_p.backH / (kTableY - 1);
    r = radius(theta, y);
    rTheta = (radius(theta + dt, y) - radius(theta - dt, y)) / (2.0 * dt);
    const double yc = std::clamp(y, 0.0, m_p.backH);
    const double ya = std::max(yc - dy, 0.0), yb = std::min(yc + dy, m_p.backH);
    rY = (radius(theta, yb) - radius(theta, ya)) / (yb - ya);
}

void FryBucket::rimGrad(double theta, double& h, double& hTheta) const {
    const double dt = kTwoPi / kTableT;
    h = rimHeight(theta);
    hTheta = (rimHeight(theta + dt) - rimHeight(theta - dt)) / (2.0 * dt);
}

glm::dvec3 FryBucket::toLocal(const glm::dvec3& p) const {
    const glm::dvec3 d = p - glm::dvec3(m_p.cx, m_p.floorY, m_p.cz);
    // 绕 +y 转 −yaw（R 的转置）
    return {m_cos * d.x - m_sin * d.z, d.y, m_sin * d.x + m_cos * d.z};
}

glm::dvec3 FryBucket::dirToBox(const glm::dvec3& d) const {
    // 绕 +y 转 yaw：yaw > 0 时低口（本体 −z）转向 −x，和车的航向一样「左转为正」
    return {m_cos * d.x + m_sin * d.z, d.y, -m_sin * d.x + m_cos * d.z};
}

glm::dvec3 FryBucket::toBox(const glm::dvec3& local) const {
    return glm::dvec3(m_p.cx, m_p.floorY, m_p.cz) + dirToBox(local);
}

namespace {
struct Polar {
    double rho, theta;
    glm::dvec3 er, et;  // 径向、周向单位向量（本体坐标）
};
Polar polarOf(const glm::dvec3& L) {
    Polar o;
    o.rho = std::hypot(L.x, L.z);
    o.theta = std::atan2(L.z, L.x);
    o.er = o.rho > 1e-9 ? glm::dvec3(L.x / o.rho, 0.0, L.z / o.rho) : glm::dvec3(1.0, 0.0, 0.0);
    o.et = {-o.er.z, 0.0, o.er.x};
    return o;
}
}  // namespace

double FryBucket::outerDistance(const glm::dvec3& p, glm::dvec3& n) const {
    // f(ρ, θ, y) = ρ − r(θ, y)：外壁上为 0，外面为正。柱坐标里的梯度
    //   ∇f = e_ρ − (1/ρ)·∂r/∂θ·e_θ − ∂r/∂y·e_y
    // 一阶距离近似 d ≈ f/|∇f|（离表面越近越准；侧壁只倾斜约 8°，|∇f| ≈ 1.01）
    const glm::dvec3 L = toLocal(p);
    const Polar pc = polarOf(L);
    double r, rt, ry;
    radiusGrad(pc.theta, L.y, r, rt, ry);
    const double f = pc.rho - r;
    const glm::dvec3 g = pc.er - (pc.rho > 1e-9 ? rt / pc.rho : 0.0) * pc.et - ry * glm::dvec3(0.0, 1.0, 0.0);
    const double gl = glm::length(g);
    n = dirToBox(g / gl);
    return f / gl;
}

double FryBucket::wallDistance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const {
    const double t = m_p.wall;
    // ① 纸板壳：外壁往里 t 这一层。到壳的距离 = |d + t/2| − t/2（壳的中面在 d = −t/2）
    glm::dvec3 nd;
    const double d = outerDistance(p, nd);
    const double a = std::abs(d + 0.5 * t) - 0.5 * t;
    const glm::dvec3 na = d + 0.5 * t >= 0.0 ? nd : -nd;
    // ② 桶沿以上裁掉：g = y − h(θ)，同样用 g/|∇g| 当距离
    const glm::dvec3 L = toLocal(p);
    const Polar pc = polarOf(L);
    double h, ht;
    rimGrad(pc.theta, h, ht);
    const glm::dvec3 gv = glm::dvec3(0.0, 1.0, 0.0) - (pc.rho > 1e-9 ? ht / pc.rho : 0.0) * pc.et;
    const double gl = glm::length(gv);
    const double b = (L.y - h) / gl;
    const glm::dvec3 nb = dirToBox(gv / gl);
    const double dist = intersectSdf(a, na, b, nb, n);
    q = p - dist * n;
    return dist;
}

double FryBucket::bottomDistance(const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const {
    const double t = m_p.wall;
    const glm::dvec3 L = toLocal(p);
    const Polar pc = polarOf(L);
    // ① 水平方向：底板的外轮廓就是 y = 0 那一圈截面
    double r, rt, ry;
    radiusGrad(pc.theta, 0.0, r, rt, ry);
    const glm::dvec3 g = pc.er - (pc.rho > 1e-9 ? rt / pc.rho : 0.0) * pc.et;
    const double gl = glm::length(g);
    const double a = (pc.rho - r) / gl;
    const glm::dvec3 na = dirToBox(g / gl);
    // ② 竖直方向：0 ≤ y ≤ t 的一层板
    const double b = std::abs(L.y - 0.5 * t) - 0.5 * t;
    const glm::dvec3 nb(0.0, L.y >= 0.5 * t ? 1.0 : -1.0, 0.0);
    const double dist = intersectSdf(a, na, b, nb, n);
    q = p - dist * n;
    return dist;
}

bool FryBucket::inOutline(const glm::dvec3& p) const {
    const glm::dvec3 L = toLocal(p);
    const Polar pc = polarOf(L);
    const double y = std::clamp(L.y, 0.0, rimHeight(pc.theta));
    return pc.rho < radius(pc.theta, y);
}

bool FryBucket::inCavity(const glm::dvec3& p) const {
    const glm::dvec3 L = toLocal(p);
    if (L.y <= m_p.wall) return false;
    const Polar pc = polarOf(L);
    if (L.y >= rimHeight(pc.theta)) return false;
    glm::dvec3 n;
    return outerDistance(p, n) < -m_p.wall;
}

void FryBucket::meshData(std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx, int segU, int segV) const {
    v.clear();
    idx.clear();
    const double t = m_p.wall;
    const auto vert = [&](const glm::dvec3& localPos, const glm::dvec3& localN) {
        v.push_back({glm::vec3(toBox(localPos)), glm::vec3(dirToBox(localN))});
        return static_cast<uint32_t>(v.size() - 1);
    };
    const auto grid = [&](uint32_t base, int cols, int rows) {  // (cols + 1) × (rows + 1) 个顶点，按行存
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c) {
                const uint32_t a = base + static_cast<uint32_t>(r * (cols + 1) + c);
                const uint32_t b = a + 1, d = a + static_cast<uint32_t>(cols + 1), e = d + 1;
                idx.insert(idx.end(), {a, b, e, a, e, d});
            }
    };
    const double vIn0 = vAtHeight(t);
    // ---- 外壁：每一列从桶底 (v = 0) 到桶沿 (v = v_top(u))——桶沿是裁出来的，网格正好贴着它 ----
    const uint32_t outer = static_cast<uint32_t>(v.size());
    for (int r = 0; r <= segV; ++r)
        for (int c = 0; c <= segU; ++c) {
            const double u = static_cast<double>(c) / segU;
            const double vv = vTopAtU(u) * r / segV;
            vert(surface(u, vv).p, outwardNormal(u, vv));
        }
    grid(outer, segU, segV);
    // ---- 内壁：外壁沿法线往里偏移纸板厚度，从内底 (y = t) 到桶沿 ----
    const uint32_t inner = static_cast<uint32_t>(v.size());
    for (int r = 0; r <= segV; ++r)
        for (int c = 0; c <= segU; ++c) {
            const double u = static_cast<double>(c) / segU;
            const double vv = lerp(vIn0, vTopAtU(u), static_cast<double>(r) / segV);
            const glm::dvec3 n = outwardNormal(u, vv);
            vert(surface(u, vv).p - t * n, -n);
        }
    grid(inner, segU, segV);
    // ---- 桶沿：外壁顶边和内壁顶边之间的窄条，法线 = 沿桶沿的切向 × 由外到内（取朝上的那一侧）----
    const uint32_t rim = static_cast<uint32_t>(v.size());
    for (int c = 0; c <= segU; ++c) {
        const double u = static_cast<double>(c) / segU, du = 1.0 / segU;
        const double vt = vTopAtU(u);
        const glm::dvec3 n = outwardNormal(u, vt);
        const glm::dvec3 po = surface(u, vt).p, pi = po - t * n;
        const glm::dvec3 tan = surface(u + du, vTopAtU(u + du)).p - surface(u - du, vTopAtU(u - du)).p;
        glm::dvec3 up = glm::normalize(glm::cross(tan, pi - po));
        if (up.y < 0.0) up = -up;
        vert(po, up);
        vert(pi, up);
    }
    for (int c = 0; c < segU; ++c) {
        const uint32_t a = rim + static_cast<uint32_t>(2 * c);
        idx.insert(idx.end(), {a, a + 2, a + 3, a, a + 3, a + 1});
    }
    // ---- 底：外底面（y = 0，朝下）和内底面（y ≈ t，朝上），都从中心扇形展开（截面是星形的）----
    const auto fan = [&](double y, bool innerFloor) {
        const glm::dvec3 nn(0.0, innerFloor ? 1.0 : -1.0, 0.0);
        const uint32_t center = vert({0.0, y, 0.0}, nn);
        for (int c = 0; c <= segU; ++c) {
            const double u = static_cast<double>(c) / segU;
            glm::dvec3 q = innerFloor ? surface(u, vIn0).p - t * outwardNormal(u, vIn0) : surface(u, 0.0).p;
            vert(q, nn);
        }
        for (int c = 0; c < segU; ++c) idx.insert(idx.end(), {center, center + 1 + c, center + 2 + c});
    };
    fan(0.0, false);
    fan(t, true);
}

// ============================== 三种容器 ==============================

std::vector<Frustum> ContainerParams::solids() const {
    std::vector<Frustum> s(3);
    // 可乐杯：杯身是锥台，盖子比杯口宽一圈（盖檐 3 mm），连盖一起当一个锥台
    s[0] = {cup.cx, cup.cz, floorY, floorY + cup.h + cup.lidH, cup.r0, cup.r1 + 0.003};
    // 外卖酸辣粉圆碗：上宽下窄的锥台 + 盖檐
    s[1] = {tub.cx, tub.cz, floorY, floorY + tub.h + tub.lidH, tub.r0, tub.r + 0.0025};
    // 盘子：底下是圈足（footR），往上张开到盘沿（r）；盘心的凹面不算，当实心
    s[2] = {plate.cx, plate.cz, floorY, floorY + plate.h, plate.footR, plate.r};
    return s;
}

std::vector<glm::dvec3> profileControls(const std::vector<ProfilePoint>& pts) {
    std::vector<glm::dvec3> c;
    const size_t n = pts.size();
    for (size_t k = 0; k < n; ++k) {
        const glm::dvec3 P(pts[k].rho, pts[k].y, 0.0);
        const bool interior = k > 0 && k + 1 < n;
        if (!interior || pts[k].fillet <= 0.0) {
            c.push_back(P);
            continue;
        }
        const glm::dvec3 A(pts[k - 1].rho, pts[k - 1].y, 0.0), B(pts[k + 1].rho, pts[k + 1].y, 0.0);
        // 圆角点不能越过边的一半（否则和相邻拐角的点交叉）
        const double fin = std::min(pts[k].fillet, 0.45 * glm::length(P - A));
        const double fout = std::min(pts[k].fillet, 0.45 * glm::length(B - P));
        c.push_back(P - fin * glm::normalize(P - A));
        c.push_back(P);
        c.push_back(P + fout * glm::normalize(B - P));
    }
    return c;
}

void revolveMesh(const std::vector<glm::dvec3>& profileCtrl, const glm::dvec3& axisBase, int samples, int segs,
                 std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx) {
    const gfx::KnotVector kv = gfx::KnotVector::clamped(static_cast<int>(profileCtrl.size()), 3);
    const uint32_t base = static_cast<uint32_t>(v.size());
    glm::dvec2 lastN(0.0, -1.0);
    for (int k = 0; k <= samples; ++k) {
        const gfx::CurvePoint c = gfx::evalCurve(kv, profileCtrl, static_cast<double>(k) / samples);
        // 剖面上的法线：切向 (dρ, dy) 的右手边 (dy, −dρ)——剖面从轴底往外、往上、再往里绕回轴顶，右手边就是外面
        const glm::dvec2 tan(c.d1.x, c.d1.y);
        const double tl = glm::length(tan);
        const glm::dvec2 n2 = tl > 1e-12 ? glm::dvec2(tan.y, -tan.x) / tl : lastN;
        lastN = n2;
        for (int s = 0; s <= segs; ++s) {
            const double a = kTwoPi * s / segs;
            const double ca = std::cos(a), sa = std::sin(a);
            const glm::dvec3 pos = axisBase + glm::dvec3(c.p.x * ca, c.p.y, c.p.x * sa);
            const glm::dvec3 nrm(n2.x * ca, n2.y, n2.x * sa);
            v.push_back({glm::vec3(pos), glm::vec3(nrm)});
        }
    }
    for (int k = 0; k < samples; ++k)
        for (int s = 0; s < segs; ++s) {
            const uint32_t a = base + static_cast<uint32_t>(k * (segs + 1) + s);
            const uint32_t b = a + 1, d = a + static_cast<uint32_t>(segs + 1), e = d + 1;
            idx.insert(idx.end(), {a, e, b, a, d, e});
        }
}

namespace {
constexpr int kProfileSamples = 96;
constexpr int kRevolveSegs = 64;
constexpr double kFillet = 0.003;  // 塑料、瓷的棱都是圆的：拐角圆角控制点离拐角 3 mm

MeshData revolve(const std::vector<glm::dvec3>& prof, double cx, double y0, double cz) {
    MeshData m;
    revolveMesh(prof, {cx, y0, cz}, kProfileSamples, kRevolveSegs, m.v, m.i);
    return m;
}
}  // namespace

std::vector<glm::dvec3> cupBodyProfile(const CupParams& p) {
    // 杯底中心 → 杯底外沿 → 斜着往上到杯口 → 杯口往里卷一点（被盖子盖住）
    return profileControls({{0.0, 0.0, 0.0},
                            {p.r0, 0.0, kFillet},
                            {p.r1, p.h, kFillet},
                            {p.r1 - 0.004, p.h - 0.002, 0.0}});
}

MeshData cupBodyMesh(const CupParams& p, double floorY) { return revolve(cupBodyProfile(p), p.cx, floorY, p.cz); }

MeshData cupLidMesh(const CupParams& p, double floorY) {
    // 盖檐从杯口下 6 mm 往上包住杯口，然后是拱顶：檐外沿 → 檐顶 → 拱顶最高处（中心）
    const double R = p.r1 + 0.003;
    return revolve(profileControls({{R - 0.0015, p.h - 0.006, 0.0},
                                    {R, p.h - 0.006, 0.001},
                                    {R, p.h + 0.002, 0.002},
                                    {0.75 * R, p.h + 0.6 * p.lidH, 0.006},
                                    {0.35 * R, p.h + p.lidH, 0.006},
                                    {0.0, p.h + p.lidH, 0.0}}),
                   p.cx, floorY, p.cz);
}

MeshData strawMesh(const CupParams& p, double floorY) {
    // 一根细管（剖面：底面中心 → 底边 → 顶边 → 顶面中心），先竖着生成，再倾斜、挪到盖子上的吸管孔
    MeshData m;
    const std::vector<glm::dvec3> prof = profileControls(
        {{0.0, 0.0, 0.0}, {p.strawR, 0.0, 0.0005}, {p.strawR, p.strawLen, 0.0005}, {0.0, p.strawLen, 0.0}});
    revolveMesh(prof, glm::dvec3(0.0), 24, 16, m.v, m.i);
    // 吸管从杯底附近斜着插出来：绕 z 轴往 +x 倾斜，底端在杯里
    const double tilt = glm::radians(p.strawTiltDeg);
    const double c = std::cos(tilt), s = std::sin(tilt);
    const glm::dvec3 bottom(p.cx + p.strawOffset - (p.h * 0.8) * std::tan(tilt), floorY + p.h * 0.2, p.cz);
    for (gfx::Vertex& vx : m.v) {
        const glm::dvec3 q(vx.pos), n(vx.normal);
        const glm::dvec3 qr(c * q.x + s * q.y, -s * q.x + c * q.y, q.z);  // 绕 −z 转 tilt：+y 轴倒向 +x
        const glm::dvec3 nr(c * n.x + s * n.y, -s * n.x + c * n.y, n.z);
        vx.pos = glm::vec3(bottom + qr);
        vx.normal = glm::vec3(nr);
    }
    return m;
}

MeshData tubBodyMesh(const TubParams& p, double floorY) {
    // T026 修订：外卖圆形酸辣粉碗——底窄口宽的斜壁圆碗，底部微收圈足，碗口下方一道防叠粘外扩台阶
    const double r0 = std::min(p.r0, p.r);
    const double r1 = p.r;
    const double stepY = std::max(0.012, p.h - 0.009);
    const double rStep = lerp(r0, r1, stepY / std::max(p.h, 1e-3));
    return revolve(profileControls({{0.0, 0.002, 0.0},
                                    {std::max(0.005, r0 - 0.005), 0.002, 0.002},
                                    {std::max(0.006, r0 - 0.002), 0.0, 0.0015},
                                    {r0, 0.001, 0.003},
                                    {rStep - 0.001, stepY, 0.002},
                                    {rStep + 0.0015, stepY + 0.002, 0.0015},
                                    {r1, p.h, 0.002},
                                    {r1 - 0.003, p.h - 0.001, 0.0}}),
                   p.cx, floorY, p.cz);
}

MeshData tubLidMesh(const TubParams& p, double floorY) {
    // 白色塑料扣盖：外圈防漏卡扣裙边包住碗口 + 外沿密封凸环 + 内凹平顶 + 中心一圈细压环
    const double R = p.r + 0.0025, top = p.h + p.lidH;
    return revolve(profileControls({{R - 0.0015, p.h - 0.006, 0.0},
                                    {R, p.h - 0.006, 0.001},
                                    {R, p.h + 0.002, 0.0015},
                                    {R - 0.0015, top, 0.002},
                                    {R - 0.006, top, 0.0015},
                                    {R - 0.0085, top - 0.0025, 0.0015},
                                    {R - 0.013, top - 0.0020, 0.002},
                                    {0.45 * R, top - 0.0010, 0.003},
                                    {0.42 * R, top - 0.0022, 0.001},
                                    {0.39 * R, top - 0.0010, 0.001},
                                    {0.0, top - 0.0005, 0.0}}),
                   p.cx, floorY, p.cz);
}

std::vector<glm::dvec3> plateProfile(const PlateParams& p) {
    // 底面中心（略抬起）→ 圈足 → 往外往上张开到盘沿 → 盘沿顶 → 盘里往下到盘心
    const double well = plateWellY(p);  // 盘心离箱底多高
    return profileControls({{0.0, 0.004, 0.0},
                            {p.footR - 0.004, 0.004, 0.002},
                            {p.footR, 0.0, 0.001},
                            {p.footR + 0.004, 0.0, 0.002},
                            {p.r, p.h - 0.002, 0.003},
                            {p.r - 0.004, p.h, 0.002},
                            {p.r - 0.014, p.h - 0.004, 0.006},
                            {0.55 * p.r, well, 0.010},
                            {0.0, well, 0.0}});
}

double plateWellY(const PlateParams& p) { return 0.35 * p.h; }

std::vector<glm::dvec2> plateSection(const PlateParams& p) {
    // 按 plateProfile 的拐点：轴上的底 → 外沿底 → 盘沿外侧 → 盘沿顶 → 盘沿内侧往下 → 盘心 → 轴
    const double well = plateWellY(p);
    return {{0.0, 0.0}, {p.r, 0.0}, {p.r, p.h - 0.002}, {p.r - 0.004, p.h}, {p.r - 0.014, p.h - 0.004}, {0.55 * p.r, well}, {0.0, well}};
}

MeshData plateMesh(const PlateParams& p, double floorY) { return revolve(plateProfile(p), p.cx, floorY, p.cz); }

}  // namespace box
