#include "gfx/dreamcar/dream_car.h"

#include <algorithm>

#include "gfx/dreamcar/dc_build.h"
#include "gfx/dreamcar/dc_sweep.h"

namespace gfx {
namespace {

// dream car 坐标 → 我们的局部坐标：(x, y, z) → (z, y, −x)·scale
glm::vec3 toLocal(const dreamcar::Vec3& p, float s) {
    return glm::vec3(static_cast<float>(p.z), static_cast<float>(p.y), static_cast<float>(-p.x)) * s;
}
glm::vec3 toLocalDir(const dreamcar::Vec3& n) {
    return glm::vec3(static_cast<float>(n.z), static_cast<float>(n.y), static_cast<float>(-n.x));
}

void addTri(std::vector<Vertex>& v, std::vector<uint32_t>& idx, const dreamcar::Triangle& t, float s) {
    for (const auto& c : t) {
        idx.push_back(static_cast<uint32_t>(v.size()));
        v.push_back({toLocal(c.p, s), toLocalDir(c.n)});
    }
}

// 轴对齐的盒子（dream car 坐标的两个角），6 个面各两片三角形
void addBox(std::vector<Vertex>& v, std::vector<uint32_t>& idx, dreamcar::Vec3 a, dreamcar::Vec3 b, float s) {
    std::vector<Vertex> cv;
    std::vector<uint32_t> ci;
    Mesh::cubeData(cv, ci);  // 单位立方体，中心在原点
    const dreamcar::Vec3 c{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5};
    const dreamcar::Vec3 h{std::abs(b.x - a.x), std::abs(b.y - a.y), std::abs(b.z - a.z)};
    const auto base = static_cast<uint32_t>(v.size());
    for (const Vertex& q : cv) {
        const dreamcar::Vec3 p{c.x + q.pos.x * h.x, c.y + q.pos.y * h.y, c.z + q.pos.z * h.z};
        v.push_back({toLocal(p, s), toLocalDir({q.normal.x, q.normal.y, q.normal.z})});
    }
    for (uint32_t i : ci) idx.push_back(base + i);
}

// 椭球（后视镜壳）：和原作业 ellipsoid() 一样的经纬网格，改成三角形
void addEllipsoid(std::vector<Vertex>& v, std::vector<uint32_t>& idx, dreamcar::Vec3 center, dreamcar::Vec3 r, float s) {
    const int nu = 6, nv = 10;  // 原作业 12 × 20；后视镜很小，减半
    auto pt = [&](int i, int j) {
        const double a = -dreamcar::PI / 2 + dreamcar::PI * i / nu, b = 2 * dreamcar::PI * j / nv;
        const dreamcar::Vec3 p{std::cos(a) * std::cos(b), std::sin(a), std::cos(a) * std::sin(b)};
        const dreamcar::Vec3 n = dreamcar::unit({p.x / r.x, p.y / r.y, p.z / r.z});
        return Vertex{toLocal({center.x + p.x * r.x, center.y + p.y * r.y, center.z + p.z * r.z}, s), toLocalDir(n)};
    };
    for (int i = 0; i < nu; ++i)
        for (int j = 0; j < nv; ++j) {
            const auto base = static_cast<uint32_t>(v.size());
            v.push_back(pt(i, j));
            v.push_back(pt(i + 1, j));
            v.push_back(pt(i + 1, j + 1));
            v.push_back(pt(i, j + 1));
            for (uint32_t k : {0u, 1u, 2u, 0u, 2u, 3u}) idx.push_back(base + k);
        }
}

}  // namespace

DreamCarModel buildDreamCar(int steps, float scale, bool coarse) {
    using namespace dreamcar;
    DreamCarModel m;
    const std::vector<Panel> panels = buildCar(steps, 0.0, coarse ? 1 : 6);

    // 原作业 drawPanels：车顶（canopy）上按三组平面叠一层漆面，叠出来的就是窗框和车顶。
    // glClipPlane 保留 a·x + b·y + c·z + d ≥ 0 的部分；这里对三角形的重心做同样的判断
    const double frontOffset = -.12 + .95 * design.roofHeight;
    const double rearOffset = .78 + .75 * design.roofHeight;
    const std::vector<std::vector<std::array<double, 4>>> overlays = {
        {{-1, -.95, 0, frontOffset}, {1, -.75, 0, rearOffset}, {0, 1, 0, -(design.roofHeight - .14)}},
        {{1, .95, 0, -frontOffset + .035}, {-1, -.95, 0, frontOffset + .035}},
        {{-1, .75, 0, -rearOffset + .045}, {1, -.75, 0, rearOffset + .045}},
    };
    auto isFrame = [&](const Triangle& t) {
        const Vec3 c = (t[0].p + t[1].p + t[2].p) * (1.0 / 3.0);
        for (const auto& planes : overlays) {
            bool inside = true;
            for (const auto& pl : planes) inside = inside && (pl[0] * c.x + pl[1] * c.y + pl[2] * c.z + pl[3] >= 0.0);
            if (inside) return true;
        }
        return false;
    };

    for (const Panel& p : panels) {
        for (const Triangle& t : p.mesh.triangles) {
            if (p.name == "canopy") {
                if (isFrame(t)) addTri(m.paintV, m.paintI, t, scale);
                else addTri(m.glassV, m.glassI, t, scale);
            } else if (p.name == "underbody" || p.name == "wheel-wells") {
                addTri(m.blackV, m.blackI, t, scale);
            } else {
                addTri(m.paintV, m.paintI, t, scale);
            }
        }
    }
    // 轮胎和排气管（扫掠体）。原作业 buildSweeps() 用 64 段路径 × 16 边的截面，四个轮胎加两根排气管
    // 一共 1 万多个三角形，比整个车身还多；城市里一辆车只有几十个像素高，这里用同一个 sweepCircle、
    // 同样的路径和半径，只把分段降到 20 × 8（轮胎）和 8 × 6（排气管）
    for (double x : {-design.axle, design.axle})
        for (double z : {-design.wheelZ, design.wheelZ}) {
            std::vector<Vec3> path;
            const int seg = coarse ? 10 : 20;
            for (int i = 0; i < seg; ++i) {
                const double t = 2 * PI * i / seg;
                path.push_back({x + 0.38 * std::cos(t), design.wheelY + 0.38 * std::sin(t), z});
            }
            for (const Triangle& t : sweepCircle(path, 0.12, coarse ? 6 : 8, true, {}).mesh.triangles) addTri(m.blackV, m.blackI, t, scale);
        }
    for (double z : {-0.55, 0.55}) {
        std::vector<Vec3> path;
        const std::array<Vec3, 4> p{{{-2.55, 0.46, z}, {-2.75, 0.44, z}, {-2.92, 0.43, z}, {-3.06, 0.43, z}}};
        const int seg = coarse ? 4 : 8;
        for (int i = 0; i <= seg; ++i) {
            const auto b = bernstein(i / static_cast<double>(seg));
            Vec3 v{};
            for (int j = 0; j < 4; ++j) v = v + p[j] * b[j];
            path.push_back(v);
        }
        for (const Triangle& t : sweepCircle(path, 0.085, coarse ? 4 : 6, false, {}).mesh.triangles) addTri(m.blackV, m.blackI, t, scale);
    }

    // 原作业 drawDetails 里的盒子：前唇、扩散器、两侧裙边、后视镜座；后视镜壳是漆面
    addBox(m.blackV, m.blackI, {2.77, .27, -1.04}, {3.06, .32, 1.04}, scale);
    addBox(m.blackV, m.blackI, {-3.03, .31, -.84}, {-2.98, .65, .84}, scale);
    for (int side : {-1, 1}) {
        const double z = side * 1.17;
        addBox(m.blackV, m.blackI, {-1.20, .29, z - .025}, {1.20, .36, z + .025}, scale);
        addBox(m.blackV, m.blackI, {.58, 1.13, std::min(side * .96, side * 1.32)}, {.68, 1.18, std::max(side * .96, side * 1.32)}, scale);
        addEllipsoid(m.paintV, m.paintI, {.62, 1.20, side * 1.37}, {.19, .075, .12}, scale);
        // 尾灯：原作业是车尾一条红色的扁盒子（左右各一段），这里单独记下，画的时候刹车就点亮
        const Vec3 a{-3.025, .87, std::min(side * .23, side * .88)}, b{-2.98, .94, std::max(side * .23, side * .88)};
        const Vec3 c{(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2};
        m.lampCenter[side > 0 ? 1 : 0] = toLocal(c, scale);
        m.lampSize = glm::abs(glm::vec3(static_cast<float>(b.z - a.z), static_cast<float>(b.y - a.y), static_cast<float>(b.x - a.x))) * scale;
    }

    // 包围盒和三角形数
    m.boundsMin = glm::vec3(1e9f);
    m.boundsMax = glm::vec3(-1e9f);
    for (const auto* vs : {&m.paintV, &m.glassV, &m.blackV})
        for (const Vertex& q : *vs) {
            m.boundsMin = glm::min(m.boundsMin, q.pos);
            m.boundsMax = glm::max(m.boundsMax, q.pos);
        }
    m.triangles = (m.paintI.size() + m.glassI.size() + m.blackI.size()) / 3;
    return m;
}

}  // namespace gfx
