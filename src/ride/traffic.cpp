#include "ride/traffic.h"

#include <algorithm>
#include <cmath>

#include "core/rng.h"

namespace ride {

double cycleLength(const TrafficParams& p) { return 2.0 * (p.green + p.yellow); }

LightPhase phaseAt(const TrafficParams& p, double phase, LightAxis axis, double t) {
    const double G = p.green, Y = p.yellow, C = cycleLength(p);
    if (C <= 0.0) return {LightColor::Green, 0.0};
    // τ = (t + φ·C) mod C。t ≥ 0、φ ∈ [0, 1)，fmod 的结果在 [0, C)；一小时（t = 3600）时
    // double 的相对精度 1e-16，绝对误差约 1e-12 s，远小于一个物理步（8.3 ms），不会漂
    double tau = std::fmod(t + phase * C, C);
    if (axis == LightAxis::Z) tau = std::fmod(tau + C - (G + Y), C);  // Z 方向整体晚 G + Y
    if (tau < G) return {LightColor::Green, G - tau};
    if (tau < G + Y) return {LightColor::Yellow, G + Y - tau};
    return {LightColor::Red, C - tau};
}

namespace {

// 网格上 (gi, gj) 路口的某个角（sx, sz = ±1）有没有街区（也就有没有人行道放灯杆）
bool cornerHasBlock(int gi, int gj, int sx, int sz) {
    const int bi = gi + (sx > 0 ? 0 : -1);
    const int bj = gj + (sz > 0 ? 0 : -1);
    return bi >= 0 && bi < kBlocks && bj >= 0 && bj < kBlocks;
}

int sgn(double v) { return v > 0 ? 1 : -1; }

}  // namespace

TrafficLights TrafficLights::build(const CityLayout& city, const TrafficParams& P, std::uint64_t seed) {
    TrafficLights out;
    out.m_params = P;
    if (!P.enabled) return out;
    const CityParams& cp = city.params;
    core::Pcg32 rng(seed, 57);  // 城市布局 54、路面事件 55、减速带缺口 56
    for (size_t pi = 0; pi < city.points.size(); ++pi) {
        const CityPoint& pt = city.points[pi];
        if (pt.kind != CityPoint::Kind::Intersection) continue;
        // 每个路口总是取两个数（见头文件），每次取数单独一句（求值顺序，tech-spec §5）
        const double uHas = rng.uniform();
        const double uPhase = rng.uniform();
        const bool mi = lineClass(pt.gi) == RoadClass::Major;
        const bool mj = lineClass(pt.gj) == RoadClass::Major;
        const bool edgeI = pt.gi == 0 || pt.gi == kLines - 1;
        const bool edgeJ = pt.gj == 0 || pt.gj == kLines - 1;
        if (edgeI && edgeJ) continue;  // 地图四角的 L 形弯
        bool has = false;
        if (mi && mj) has = true;
        else if (mi || mj) has = uHas < P.lightProb;
        if (!has) continue;

        TrafficLight L;
        L.point = static_cast<int>(pi);
        L.gi = pt.gi;
        L.gj = pt.gj;
        L.center = pt.pos;
        L.phase = uPhase;
        const int li = static_cast<int>(out.m_lights.size());
        // 路口方块的半边长：x 方向是竖线 gi 的路宽一半，z 方向是横线 gj 的路宽一半
        const double hx = 0.5 * lineWidth(cp, pt.gi), hz = 0.5 * lineWidth(cp, pt.gj);

        // 四个来车方向（n = 进路口的方向）。从哪边来，那边就得有路段
        struct Dir { glm::dvec2 n; bool exists; };
        const Dir dirs[4] = {
            {{0.0, -1.0}, pt.gj < kLines - 1},  // 从 +z 那边来，往 −z 走
            {{0.0, 1.0}, pt.gj > 0},            // 从 −z 来
            {{-1.0, 0.0}, pt.gi < kLines - 1},  // 从 +x 来
            {{1.0, 0.0}, pt.gi > 0},            // 从 −x 来
        };
        for (const Dir& d : dirs) {
            if (!d.exists) continue;
            Approach a;
            a.light = li;
            a.n = d.n;
            a.axis = d.n.x != 0.0 ? LightAxis::X : LightAxis::Z;
            const glm::dvec2 r = a.right();
            // 沿行车方向，路口方块的半边长；横向，这条路车行道的半宽
            const double halfAlong = a.axis == LightAxis::X ? hx : hz;
            a.halfW = a.axis == LightAxis::X ? hz : hx;
            a.stop = pt.pos - d.n * (halfAlong + P.stopLineM);

            // 灯杆：远侧右手转角 → 远侧左手 → 近侧右手 → 近侧左手，取第一个在地图上（有街区）的角
            const glm::dvec2 cand[4] = {d.n * halfAlong + r * a.halfW, d.n * halfAlong - r * a.halfW,
                                        -d.n * halfAlong + r * a.halfW, -d.n * halfAlong - r * a.halfW};
            glm::dvec2 corner = cand[0];
            for (const glm::dvec2& c : cand) {
                if (cornerHasBlock(pt.gi, pt.gj, sgn(c.x), sgn(c.y))) { corner = c; break; }
            }
            const glm::dvec2 into(sgn(corner.x), sgn(corner.y));  // 从路缘转角往人行道里
            a.pole = pt.pos + corner + into * P.poleInset;
            // 灯箱：沿行车方向和灯杆对齐，横向挪到来车车道（右半边）的中间
            const double laneLat = glm::dot(pt.pos, r) + 0.5 * a.halfW;
            a.head = a.pole + r * (laneLat - glm::dot(a.pole, r));

            L.approaches.push_back(static_cast<int>(out.m_approaches.size()));
            out.m_approaches.push_back(a);
        }
        out.m_lights.push_back(L);
    }
    return out;
}

LightPhase TrafficLights::phase(int approach, double t) const {
    const Approach& a = m_approaches[static_cast<size_t>(approach)];
    return phaseAt(m_params, m_lights[static_cast<size_t>(a.light)].phase, a.axis, t);
}

TrafficLights::Ahead TrafficLights::ahead(const glm::dvec2& pos, const glm::dvec2& fwd, double maxDist,
                                          double slack) const {
    Ahead best;
    for (size_t i = 0; i < m_approaches.size(); ++i) {
        const Approach& a = m_approaches[i];
        if (glm::dot(fwd, a.n) <= 0.3) continue;              // 车头没朝着这个路口
        const double d = glm::dot(a.stop - pos, a.n);         // > 0：还没到停止线
        if (d < 0.0 || d > maxDist) continue;
        if (std::abs(glm::dot(pos - a.stop, a.right())) > a.halfW + slack) continue;  // 不在这条路上
        if (best.approach < 0 || d < best.dist) {
            best.approach = static_cast<int>(i);
            best.dist = d;
        }
    }
    return best;
}

int TrafficLights::crossed(const glm::dvec2& p0, const glm::dvec2& p1) const {
    for (size_t i = 0; i < m_approaches.size(); ++i) {
        const Approach& a = m_approaches[i];
        // s = 沿 n 相对停止线的位置：s < 0 在外侧（还没进），s ≥ 0 在内侧。只认 外 → 内
        const double s0 = glm::dot(p0 - a.stop, a.n), s1 = glm::dot(p1 - a.stop, a.n);
        if (!(s0 < 0.0 && s1 >= 0.0)) continue;
        // 横向：越线那一刻在整条车行道以内（逆行闯进去也算；从人行道绕过不算，D058 ⑤）
        if (std::abs(glm::dot(p1 - a.stop, a.right())) > a.halfW) continue;
        return static_cast<int>(i);
    }
    return -1;
}

std::vector<Aabb2> TrafficLights::poleColliders() const {
    std::vector<Aabb2> out;
    out.reserve(m_approaches.size());
    const double h = 0.5 * m_params.poleSize;
    for (const Approach& a : m_approaches) out.push_back({a.pole - glm::dvec2(h), a.pole + glm::dvec2(h)});
    return out;
}

int RedRunDetector::step(const TrafficLights& lights, const glm::dvec2& p0, const glm::dvec2& p1, double t) {
    m_last = -1;
    if (glm::length(p1 - p0) > kTeleport) return -1;  // 瞬移（重开、下一单）
    const int a = lights.crossed(p0, p1);
    if (a < 0) return -1;
    if (lights.phase(a, t).color != LightColor::Red) return -1;
    ++m_count;
    m_last = a;
    return a;
}

}  // namespace ride
