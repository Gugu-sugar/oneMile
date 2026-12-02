#include "ride/collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ride/city_gen.h"

namespace ride {

bool obbVsAabb(const Obb2& a, const Aabb2& b, Contact& out) {
    const glm::dvec2 bc = b.center(), bh = b.half();
    const glm::dvec2 d = a.center - bc;  // 从盒子中心指向车中心
    const glm::dvec2 axes[4] = {{1.0, 0.0}, {0.0, 1.0}, a.u, a.v};
    double best = std::numeric_limits<double>::max();
    glm::dvec2 bestAxis(0.0);
    for (const glm::dvec2& ax : axes) {
        // 一个矩形在单位轴 ax 上的投影是一段区间，半长 = 各半轴在 ax 上投影长度之和
        const double ra = a.halfU * std::abs(glm::dot(a.u, ax)) + a.halfV * std::abs(glm::dot(a.v, ax));
        const double rb = bh.x * std::abs(ax.x) + bh.y * std::abs(ax.y);
        const double dist = glm::dot(d, ax);                 // 两个中心在这根轴上相距多远
        const double overlap = ra + rb - std::abs(dist);    // 两段区间重叠多少
        if (overlap <= 0.0) return false;                   // 找到分离轴：不相交
        if (overlap < best) {
            best = overlap;
            bestAxis = dist < 0.0 ? -ax : ax;  // 法线朝车那一侧
        }
    }
    out.normal = bestAxis;
    out.depth = best;
    return true;
}

bool obbVsObb(const Obb2& a, const Obb2& b, Contact& out) {
    // 和 obbVsAabb 同一个分离轴测试，只是 b 的两根轴不再是世界的 x、z，而是 b.u、b.v
    const glm::dvec2 d = a.center - b.center;  // 从 b 的中心指向 a 的中心
    const glm::dvec2 axes[4] = {b.u, b.v, a.u, a.v};
    double best = std::numeric_limits<double>::max();
    glm::dvec2 bestAxis(0.0);
    for (const glm::dvec2& ax : axes) {
        const double ra = a.halfU * std::abs(glm::dot(a.u, ax)) + a.halfV * std::abs(glm::dot(a.v, ax));
        const double rb = b.halfU * std::abs(glm::dot(b.u, ax)) + b.halfV * std::abs(glm::dot(b.v, ax));
        const double dist = glm::dot(d, ax);
        const double overlap = ra + rb - std::abs(dist);
        if (overlap <= 0.0) return false;
        if (overlap < best) {
            best = overlap;
            bestAxis = dist < 0.0 ? -ax : ax;
        }
    }
    out.normal = bestAxis;
    out.depth = best;
    return true;
}

std::vector<Aabb2> cityColliders(const CityLayout& city, double t) {
    std::vector<Aabb2> out;
    out.reserve(city.volumes.size() + 4);
    for (const auto& v : city.volumes) {
        const Rect2 r = boundsOf(v.footprint);
        out.push_back({r.min, r.max});
    }
    // 边界墙：上下两堵占满宽度（含角），左右两堵夹在中间。墙的内侧正好贴着地图外沿
    const glm::dvec2 mn = city.mapMin, mx = city.mapMax;
    out.push_back({{mn.x - t, mn.y - t}, {mx.x + t, mn.y}});
    out.push_back({{mn.x - t, mx.y}, {mx.x + t, mx.y + t}});
    out.push_back({{mn.x - t, mn.y}, {mn.x, mx.y}});
    out.push_back({{mx.x, mn.y}, {mx.x + t, mx.y}});
    return out;
}

bool segmentVsBox(const glm::dvec3& p0, const glm::dvec3& p1, const glm::dvec3& bmin, const glm::dvec3& bmax,
                  double& tEnter) {
    // slab 法：盒子 = 三对平行平面（slab）的交集。线段在每一对平面之间的参数区间是 [t₁, t₂]，
    // 三个区间的交集非空，线段就穿过盒子；交集的起点就是进入盒子的位置
    const glm::dvec3 dir = p1 - p0;
    double t0 = 0.0, t1 = 1.0;
    for (int i = 0; i < 3; ++i) {
        if (std::abs(dir[i]) < 1e-12) {
            if (p0[i] < bmin[i] || p0[i] > bmax[i]) return false;  // 和这对平面平行，且在外面
            continue;
        }
        double a = (bmin[i] - p0[i]) / dir[i], b = (bmax[i] - p0[i]) / dir[i];
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
        if (t0 > t1) return false;
    }
    tEnter = t0;
    return true;
}

}  // namespace ride
