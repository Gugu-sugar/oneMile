#include "ride/rigid2d.h"

#include <algorithm>
#include <cmath>

namespace ride {
namespace {

glm::dvec2 perp(const glm::dvec2& r) { return {r.y, -r.x}; }

// 点 p 在不在盒子 b 里（含边，留一点容差）
bool inside(const Obb2& b, const glm::dvec2& p) {
    constexpr double kTol = 1e-9;
    const glm::dvec2 d = p - b.center;
    return std::abs(glm::dot(d, b.u)) <= b.halfU + kTol && std::abs(glm::dot(d, b.v)) <= b.halfV + kTol;
}

void corners(const Obb2& b, glm::dvec2 out[4]) {
    const glm::dvec2 eu = b.u * b.halfU, ev = b.v * b.halfV;
    out[0] = b.center + eu + ev;
    out[1] = b.center + eu - ev;
    out[2] = b.center - eu - ev;
    out[3] = b.center - eu + ev;
}

void wake(Body2& b) {
    if (b.invMass > 0.0 || b.invInertia > 0.0) b.awake = true;
}

}  // namespace

glm::dvec2 Body2::fwd() const { return {-std::sin(yaw), -std::cos(yaw)}; }
glm::dvec2 Body2::right() const { return {std::cos(yaw), -std::sin(yaw)}; }

Obb2 Body2::obb() const {
    Obb2 o;
    o.center = pos;
    o.u = fwd();
    o.v = right();
    o.halfU = halfLen;
    o.halfV = halfWid;
    return o;
}

glm::dvec2 Body2::pointVel(const glm::dvec2& p) const { return vel + omega * perp(p - pos); }

double boxInertia(double mass, double len, double wid) { return mass * (len * len + wid * wid) / 12.0; }

double cross2(const glm::dvec2& r, const glm::dvec2& n) { return glm::dot(perp(r), n); }

glm::dvec2 contactPoint(const Obb2& a, const Obb2& b, const Contact& c) {
    glm::dvec2 ca[4], cb[4];
    corners(a, ca);
    corners(b, cb);
    glm::dvec2 sum(0.0);
    int n = 0;
    for (const auto& p : ca)
        if (inside(b, p)) { sum += p; ++n; }
    for (const auto& p : cb)
        if (inside(a, p)) { sum += p; ++n; }
    if (n > 0) return sum / static_cast<double>(n);
    // 兜底：a 朝 b（−n 方向）最深的那个角 = 支撑点
    const glm::dvec2 d = -c.normal;
    return a.center + a.u * (glm::dot(a.u, d) >= 0.0 ? a.halfU : -a.halfU) +
           a.v * (glm::dot(a.v, d) >= 0.0 ? a.halfV : -a.halfV);
}

ImpulseResult applyImpulse(Body2& a, Body2& b, const glm::dvec2& p, const glm::dvec2& n, double e, double mu) {
    ImpulseResult res;
    const glm::dvec2 ra = p - a.pos, rb = p - b.pos;
    const glm::dvec2 vrel = a.pointVel(p) - b.pointVel(p);
    const double vn = glm::dot(vrel, n);
    if (vn >= 0.0) return res;  // 已经在分开（或贴着不动）：不给冲量
    const double ran = cross2(ra, n), rbn = cross2(rb, n);
    // 「有效质量」的倒数：沿 n 推一下碰撞点，两边一共会让出多少速度
    const double k = a.invMass + b.invMass + ran * ran * a.invInertia + rbn * rbn * b.invInertia;
    if (k <= 0.0) return res;
    const double jn = -(1.0 + e) * vn / k;
    a.vel += n * (jn * a.invMass);
    a.omega += ran * jn * a.invInertia;
    b.vel -= n * (jn * b.invMass);
    b.omega -= rbn * jn * b.invInertia;
    res.jn = jn;

    // 切向摩擦：把碰撞点的切向相对速度往 0 拉，冲量不超过 mu·jn（库仑摩擦锥）
    if (mu > 0.0) {
        const glm::dvec2 v2 = a.pointVel(p) - b.pointVel(p);
        const glm::dvec2 vt = v2 - n * glm::dot(v2, n);
        const double st = glm::length(vt);
        if (st > 1e-12) {
            const glm::dvec2 t = vt / st;
            const double rat = cross2(ra, t), rbt = cross2(rb, t);
            const double kt = a.invMass + b.invMass + rat * rat * a.invInertia + rbt * rbt * b.invInertia;
            if (kt > 0.0) {
                const double jt = std::min(st / kt, mu * jn);  // 大小；方向 −t
                a.vel -= t * (jt * a.invMass);
                a.omega -= rat * jt * a.invInertia;
                b.vel += t * (jt * b.invMass);
                b.omega += rbt * jt * b.invInertia;
                res.jt = jt;
            }
        }
    }
    wake(a);
    wake(b);
    return res;
}

void separate(Body2& a, Body2& b, const glm::dvec2& n, double depth, double skin) {
    const double w = a.invMass + b.invMass;
    if (w <= 0.0) return;
    const double d = depth + skin;
    a.pos += n * (d * a.invMass / w);
    b.pos -= n * (d * b.invMass / w);
}

void integrate(Body2& b, double spinDecel, double dt) {
    if (!b.awake) return;
    // 平移：和电瓶车被撞后的滑行同一个写法（T016）
    const double v0 = glm::length(b.vel);
    if (v0 > 0.0) {
        const double v1 = std::max(0.0, v0 - b.slideDecel * dt);
        const double tStop = std::min(dt, v0 / b.slideDecel);
        const glm::dvec2 dir = b.vel / v0;
        b.pos += dir * (0.5 * (v0 + v1) * tStop);
        b.vel = dir * v1;
    }
    // 转动：角速度同样匀减到 0
    const double w0 = std::abs(b.omega);
    if (w0 > 0.0) {
        const double s = b.omega > 0.0 ? 1.0 : -1.0;
        const double w1 = std::max(0.0, w0 - spinDecel * dt);
        const double tStop = std::min(dt, w0 / spinDecel);
        b.yaw += s * 0.5 * (w0 + w1) * tStop;
        b.omega = s * w1;
    }
    if (b.vel.x == 0.0 && b.vel.y == 0.0 && b.omega == 0.0) b.awake = false;
}

}  // namespace ride
