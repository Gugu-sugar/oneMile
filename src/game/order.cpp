#include "game/order.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace game {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kRadToDeg = 57.29577951308232;
constexpr int kToDest = -2;  // 「下一跳」是目的地本身（虚拟节点 X）

// 车道的右手方向：以 f 方向前进时右边是哪边。约定同车辆：f = (0, -1)（朝 -Z）时右边是 +X
glm::dvec2 rightOf(const glm::dvec2& f) { return {-f.y, f.x}; }

// 从节点 n 出发的最佳下一跳：沿着距离场下降最快的那条边。
// 如果 n 是目的地所在路段的一端，「直接开进目的地」也是一个选项（目标是虚拟节点 X，距离场值为 0）
struct Hop {
    int to = -1;          // 下一个节点；kToDest = 直接到目的地
    double cost = kInf;   // 这一跳的长度 + 下一跳的距离场
    double len = 0;       // 这一跳的长度
    glm::dvec2 dir{0.0};  // 出发方向（单位向量）
};
Hop bestHop(const RoadGraph& g, const DistanceField& df, int n) {
    const RoadPos& d = df.dest();
    const auto& ds = g.segs[static_cast<size_t>(d.seg)];
    Hop best;
    for (const auto& e : g.adj[static_cast<size_t>(n)]) {
        const glm::dvec2 out = glm::normalize(g.nodes[static_cast<size_t>(e.to)] - g.nodes[static_cast<size_t>(n)]);
        if (e.seg == d.seg) {
            const double toX = (n == ds.a) ? d.t : ds.len - d.t;
            if (toX < best.cost) best = {kToDest, toX, toX, out};
            continue;  // 沿目的地路段走到另一端一定比直接到目的地远
        }
        const double c = e.len + df.at(e.to);
        if (c < best.cost) best = {e.to, c, e.len, out};
    }
    return best;
}

}  // namespace

const char* turnName(Turn t) {
    switch (t) {
        case Turn::Straight: return "直行";
        case Turn::Left: return "左转";
        case Turn::Right: return "右转";
        case Turn::UTurn: return "掉头";
        case Turn::Arrive: return "目的地";
    }
    return "?";
}

glm::dvec2 headingDir(double heading) { return {-std::sin(heading), -std::cos(heading)}; }
double dirHeading(const glm::dvec2& d) { return std::atan2(-d.x, -d.y); }

Turn classifyTurn(const glm::dvec2& in, const glm::dvec2& out, const NavParams& p) {
    // 二维叉积 in × out = in.x·out.z − in.z·out.x。俯视（+Y 往下看）时 +X 在右、+Z 在下，
    // 车头朝 -Z（向上）往 -X（向左）拐：(0,−1) × (−1,0) = −1，所以叉积 < 0 是左转
    const double cross = in.x * out.y - in.y * out.x;
    const double dot = in.x * out.x + in.y * out.y;
    const double deg = std::atan2(std::abs(cross), dot) * kRadToDeg;  // 0..180
    if (deg < p.straightDeg) return Turn::Straight;
    if (deg > p.uturnDeg) return Turn::UTurn;
    return cross < 0 ? Turn::Left : Turn::Right;
}

RoadGraph buildRoadGraph(const ride::CityLayout& L) {
    RoadGraph g;
    std::vector<int> map(L.points.size(), -1);
    for (size_t i = 0; i < L.points.size(); ++i) {
        const auto& pt = L.points[i];
        if (pt.kind != ride::CityPoint::Kind::Intersection) continue;
        map[i] = static_cast<int>(g.nodes.size());
        g.nodes.push_back(pt.pos);
        // 路口方块：x 方向的宽度是竖线 gi 的路宽，z 方向是横线 gj 的路宽
        g.nodeHalf.emplace_back(ride::lineWidth(L.params, pt.gi) * 0.5, ride::lineWidth(L.params, pt.gj) * 0.5);
    }
    g.adj.resize(g.nodes.size());
    for (const auto& r : L.roads) {
        RoadGraph::Seg s;
        s.a = map[static_cast<size_t>(r.from)];
        s.b = map[static_cast<size_t>(r.to)];
        if (s.a < 0 || s.b < 0) continue;
        s.pa = g.nodes[static_cast<size_t>(s.a)];
        s.pb = g.nodes[static_cast<size_t>(s.b)];
        s.len = glm::length(s.pb - s.pa);
        s.width = r.width;
        s.dir = (s.pb - s.pa) / s.len;
        const int idx = static_cast<int>(g.segs.size());
        g.segs.push_back(s);
        g.adj[static_cast<size_t>(s.a)].push_back({s.b, idx, s.len});
        g.adj[static_cast<size_t>(s.b)].push_back({s.a, idx, s.len});
    }
    return g;
}

RoadPos projectToRoad(const RoadGraph& g, const glm::dvec2& p) {
    RoadPos best;
    double bestD2 = kInf;
    for (size_t i = 0; i < g.segs.size(); ++i) {
        const auto& s = g.segs[i];
        const double t = std::clamp(glm::dot(p - s.pa, s.dir), 0.0, s.len);
        const glm::dvec2 foot = s.pa + s.dir * t;
        const double d2 = glm::dot(p - foot, p - foot);
        if (d2 < bestD2) {  // 严格小于：并列时取下标小的，结果确定
            bestD2 = d2;
            best.seg = static_cast<int>(i);
            best.t = t;
            best.lateral = glm::dot(p - foot, rightOf(s.dir));
        }
    }
    return best;
}

glm::dvec2 roadPoint(const RoadGraph& g, const RoadPos& rp) {
    const auto& s = g.segs[static_cast<size_t>(rp.seg)];
    return s.pa + s.dir * rp.t + rightOf(s.dir) * rp.lateral;
}

int junctionAt(const RoadGraph& g, const glm::dvec2& p) {
    for (size_t i = 0; i < g.nodes.size(); ++i) {
        const glm::dvec2 d = glm::abs(p - g.nodes[i]);
        if (d.x <= g.nodeHalf[i].x && d.y <= g.nodeHalf[i].y) return static_cast<int>(i);
    }
    return -1;
}

std::vector<OrderSpot> orderSpots(const RoadGraph& g, const SpotParams& p,
                                  const std::function<bool(const glm::dvec2&)>& blocked) {
    std::vector<OrderSpot> out;
    for (size_t i = 0; i < g.segs.size(); ++i) {
        const auto& s = g.segs[i];
        // 路口方块沿路段方向的半宽：路段沿 z（竖线）时取方块的 z 半宽，否则取 x 半宽
        const bool alongZ = std::abs(s.dir.y) > std::abs(s.dir.x);
        const auto halfOf = [&](int n) { return alongZ ? g.nodeHalf[static_cast<size_t>(n)].y : g.nodeHalf[static_cast<size_t>(n)].x; };
        const double tMin = halfOf(s.a) + p.junctionClear, tMax = s.len - halfOf(s.b) - p.junctionClear;
        if (tMax < tMin || p.perSide <= 0) continue;
        const double lane = std::max(0.0, s.width * 0.5 - p.curbInset);
        for (int side : {+1, -1}) {
            for (int k = 0; k < p.perSide; ++k) {
                OrderSpot o;
                o.pos.seg = static_cast<int>(i);
                o.pos.t = tMin + (tMax - tMin) * (k + 0.5) / p.perSide;
                o.pos.lateral = side * lane;
                o.world = roadPoint(g, o.pos);
                // 右侧通行：在 a→b 的右边，就是顺着 a→b 开
                o.heading = dirHeading(side > 0 ? s.dir : -s.dir);
                if (blocked && blocked(o.world)) continue;
                out.push_back(o);
            }
        }
    }
    return out;
}

DistanceField::DistanceField(const RoadGraph& g, const RoadPos& dest) : m_dest(dest) {
    // Dijkstra：源点是目的地（一个在路段中间的虚拟节点 X），它到路段两端的距离就是两端的初值。
    // 节点只有 49 个，用 O(n²) 的朴素写法（每轮扫一遍找最小的未定节点），比堆更简单，结果一样
    const size_t n = g.nodes.size();
    m_d.assign(n, kInf);
    const auto& s = g.segs[static_cast<size_t>(dest.seg)];
    m_d[static_cast<size_t>(s.a)] = dest.t;
    m_d[static_cast<size_t>(s.b)] = std::min(m_d[static_cast<size_t>(s.b)], s.len - dest.t);
    std::vector<char> done(n, 0);
    for (size_t round = 0; round < n; ++round) {
        int u = -1;
        for (size_t i = 0; i < n; ++i)
            if (!done[i] && (u < 0 || m_d[i] < m_d[static_cast<size_t>(u)])) u = static_cast<int>(i);
        if (u < 0 || m_d[static_cast<size_t>(u)] == kInf) break;
        done[static_cast<size_t>(u)] = 1;
        for (const auto& e : g.adj[static_cast<size_t>(u)]) {
            const double c = m_d[static_cast<size_t>(u)] + e.len;  // 松弛
            if (c < m_d[static_cast<size_t>(e.to)]) m_d[static_cast<size_t>(e.to)] = c;
        }
    }
}

double DistanceField::from(const RoadGraph& g, const RoadPos& p) const {
    const auto& s = g.segs[static_cast<size_t>(p.seg)];
    double best = std::min(p.t + at(s.a), (s.len - p.t) + at(s.b));
    if (p.seg == m_dest.seg) best = std::min(best, std::abs(p.t - m_dest.t));
    return best;
}

NavInfo navigate(const RoadGraph& g, const DistanceField& df, const NavParams& p, const glm::dvec2& pos, double heading) {
    NavInfo info;
    const glm::dvec2 fwd = headingDir(heading);
    const glm::dvec2 destW = roadPoint(g, df.dest());
    info.route.push_back(pos);

    // ---- 第一步：车从哪个方向出发、先到哪个路口 ----
    int node = -1;          // 先到的路口（kToDest = 直接到目的地）
    glm::dvec2 dir{0.0};    // 出发方向
    double acc = 0;         // 车到 node 的距离
    const int j = junctionAt(g, pos);
    if (j >= 0) {
        // 车在路口方块里：路口的每个出口都是选项，转向按车头方向判断
        const glm::dvec2 fromCenter = pos - g.nodes[static_cast<size_t>(j)];
        double bestCost = kInf;
        Hop chosen;
        // 逐个出口算代价：bestHop 只给最好的一个，这里要加掉头惩罚，所以自己枚举
        const RoadPos& d = df.dest();
        const auto& ds = g.segs[static_cast<size_t>(d.seg)];
        for (const auto& e : g.adj[static_cast<size_t>(j)]) {
            const glm::dvec2 out = glm::normalize(g.nodes[static_cast<size_t>(e.to)] - g.nodes[static_cast<size_t>(j)]);
            Hop h;
            if (e.seg == d.seg) {
                const double toX = (j == ds.a) ? d.t : ds.len - d.t;
                h = {kToDest, toX, toX, out};
            } else {
                h = {e.to, e.len + df.at(e.to), e.len, out};
            }
            const double c = h.cost + (classifyTurn(fwd, out, p) == Turn::UTurn ? p.uturnPenalty : 0.0);
            if (c < bestCost) {
                bestCost = c;
                chosen = h;
            }
        }
        // 车已经沿出口方向走过路口中心多远（负 = 还没到中心）。用「沿出口方向的进度」而不是到中心的直线距离，
        // 这样车从路段开进路口、再开出路口时，剩余距离是连续的（和路段上的 len − t 同一个口径）
        const double progress = glm::dot(fromCenter, chosen.dir);
        info.remain = std::max(0.0, chosen.cost - progress);
        info.route.push_back(g.nodes[static_cast<size_t>(j)]);
        const Turn t = classifyTurn(fwd, chosen.dir, p);
        if (chosen.to == kToDest) {
            info.turn = t == Turn::Straight ? Turn::Arrive : t;
            info.turnDist = t == Turn::Straight ? info.remain : 0.0;
            info.route.push_back(destW);
            return info;
        }
        if (t != Turn::Straight) {
            info.turn = t;
            info.turnDist = 0;  // 就在这个路口
        }
        node = chosen.to;
        dir = chosen.dir;
        acc = chosen.len - progress;  // 车到下一个路口还有多远（同上，沿出口方向算）
        info.route.push_back(g.nodes[static_cast<size_t>(node)]);
        if (t != Turn::Straight) {
            // 动作已经定了，接着把路线走完（只为画路线）
            for (int guard = 0; guard < static_cast<int>(g.nodes.size()); ++guard) {
                const Hop h = bestHop(g, df, node);
                if (h.to == kToDest || h.to < 0) break;
                node = h.to;
                info.route.push_back(g.nodes[static_cast<size_t>(node)]);
            }
            info.route.push_back(destW);
            return info;
        }
    } else {
        // 车在路段上：往 a 端还是 b 端走（或者目的地就在这段路上，直接开过去）
        const RoadPos rp = projectToRoad(g, pos);
        const auto& s = g.segs[static_cast<size_t>(rp.seg)];
        const RoadPos& d = df.dest();
        struct Opt {
            double cost, real;
            int node;
            glm::dvec2 dir;
            double acc;
        };
        Opt opts[2] = {
            {0, (s.len - rp.t) + df.at(s.b), s.b, s.dir, s.len - rp.t},  // 往 b 端
            {0, rp.t + df.at(s.a), s.a, -s.dir, rp.t},                   // 往 a 端
        };
        if (rp.seg == d.seg) {
            // 目的地在这段路上：朝它那一头走，就是直接开到目的地
            if (d.t >= rp.t) opts[0] = {0, d.t - rp.t, kToDest, s.dir, d.t - rp.t};
            else opts[1] = {0, rp.t - d.t, kToDest, -s.dir, rp.t - d.t};
        }
        for (auto& o : opts) o.cost = o.real + (glm::dot(o.dir, fwd) < 0 ? p.uturnPenalty : 0.0);
        const Opt& c = opts[0].cost <= opts[1].cost ? opts[0] : opts[1];
        info.remain = c.real;
        const bool behind = glm::dot(c.dir, fwd) < 0;
        if (behind) {
            info.turn = Turn::UTurn;
            info.turnDist = 0;
        }
        if (c.node == kToDest) {
            if (!behind) {
                info.turn = Turn::Arrive;
                info.turnDist = c.real;
            }
            info.route.push_back(destW);
            return info;
        }
        node = c.node;
        dir = c.dir;
        acc = c.acc;
        info.route.push_back(g.nodes[static_cast<size_t>(node)]);
        if (behind) {
            for (int guard = 0; guard < static_cast<int>(g.nodes.size()); ++guard) {
                const Hop h = bestHop(g, df, node);
                if (h.to == kToDest || h.to < 0) break;
                node = h.to;
                info.route.push_back(g.nodes[static_cast<size_t>(node)]);
            }
            info.route.push_back(destW);
            return info;
        }
    }

    // ---- 沿距离场往下走：直行的路口跳过，遇到第一个要转的路口就是「下一个动作」 ----
    bool decided = false;
    for (int guard = 0; guard <= static_cast<int>(g.nodes.size()); ++guard) {
        const Hop h = bestHop(g, df, node);
        if (h.to < 0 && h.to != kToDest) break;  // 不连通（城市网格不会出现）
        const Turn t = classifyTurn(dir, h.dir, p);
        if (!decided) {
            if (t != Turn::Straight) {
                info.turn = t;
                info.turnDist = acc;
                decided = true;
            } else if (h.to == kToDest) {
                info.turn = Turn::Arrive;
                info.turnDist = acc + h.len;
                decided = true;
            }
        }
        if (h.to == kToDest) break;
        acc += h.len;
        dir = h.dir;
        node = h.to;
        info.route.push_back(g.nodes[static_cast<size_t>(node)]);
    }
    info.route.push_back(destW);
    return info;
}

double orderLimit(const OrderParams& p, double routeM) {
    // 时限 = 理想用时 × 时限系数，理想用时 = 路线长度 ÷ 巡航速度（design「核心循环」）
    return routeM / (p.cruiseKmh / 3.6) * p.limitFactor;
}

bool OrderPicker::pickDest(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p,
                           const OrderSpot& start, bool ahead, OrderPlan& out) {
    // 路线长度按「从起点、沿起点车头方向出发」的导航算（会掉头就把掉头也算进去），
    // 这样时限和玩家实际要骑的路一致。nav 的 remain 不含掉头惩罚
    const NavParams np;
    struct Cand {
        double d;
        size_t i;
        bool uturn;  // 从起点出发第一个动作就是掉头
    };
    std::vector<Cand> all;
    all.reserve(spots.size());
    for (size_t i = 0; i < spots.size(); ++i) {
        const NavInfo nav = navigate(g, DistanceField(g, spots[i].pos), np, start.world, start.heading);
        all.push_back({nav.remain, i, nav.turn == Turn::UTurn});
    }
    std::vector<size_t> ok;
    for (const auto& c : all)
        if (c.d >= p.distMin && c.d <= p.distMax && !(ahead && c.uturn)) ok.push_back(c.i);
    if (ok.empty()) {
        // 够不着（D055）：从最远的 farFraction 里抽
        std::vector<Cand> sorted = all;
        std::stable_sort(sorted.begin(), sorted.end(), [](const Cand& a, const Cand& b) { return a.d > b.d; });
        const size_t k = std::max<size_t>(1, static_cast<size_t>(std::ceil(p.farFraction * static_cast<double>(sorted.size()))));
        for (size_t i = 0; i < k && i < sorted.size(); ++i) ok.push_back(sorted[i].i);
    }
    if (ok.empty()) return false;
    const size_t pick = ok[m_rng.below(static_cast<std::uint32_t>(ok.size()))];
    out.start = start;
    out.dest = spots[pick];
    out.routeM = all[pick].d;
    out.limitS = orderLimit(p, out.routeM);
    ++m_count;
    return true;
}

bool OrderPicker::pickFirst(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p, OrderPlan& out) {
    if (spots.empty()) return false;
    // 起点随机抽；这个起点够不着 [distMin, distMax]，或者够得着的都要一开局就掉头，就换一个
    // （最多试 64 次，最后退回「最远那一档」）。第一单不让玩家一开局就掉头：起点车头朝向是随机的
    const NavParams np;
    for (int attempt = 0; attempt < 64; ++attempt) {
        const OrderSpot& s = spots[m_rng.below(static_cast<std::uint32_t>(spots.size()))];
        bool reachable = false;
        for (const auto& d : spots) {
            const NavInfo nav = navigate(g, DistanceField(g, d.pos), np, s.world, s.heading);
            if (nav.remain >= p.distMin && nav.remain <= p.distMax && nav.turn != Turn::UTurn) {
                reachable = true;
                break;
            }
        }
        if (reachable) return pickDest(g, spots, p, s, true, out);
    }
    return pickDest(g, spots, p, spots[0], false, out);
}

bool OrderPicker::pickNext(const RoadGraph& g, const std::vector<OrderSpot>& spots, const OrderParams& p,
                           const glm::dvec2& startPos, double startHeading, OrderPlan& out) {
    OrderSpot s;
    s.pos = projectToRoad(g, startPos);
    s.world = startPos;
    s.heading = startHeading;
    return pickDest(g, spots, p, s, false, out);  // 下一单从车当前位置出发：要掉头就掉头
}

}  // namespace game
