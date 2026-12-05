#include "ride/cars.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>

namespace ride {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

glm::dvec2 rightOf(const glm::dvec2& n) { return {-n.y, n.x}; }

// 路口方块沿方向 dir 的半边长：沿 x 走看竖线的路宽，沿 z 走看横线的路宽
double halfAlong(const CityLayout& city, int point, const glm::dvec2& dir) {
    const CityPoint& p = city.points[static_cast<size_t>(point)];
    return std::abs(dir.x) > 0.5 ? 0.5 * lineWidth(city.params, p.gi) : 0.5 * lineWidth(city.params, p.gj);
}

void fnv(std::uint64_t& h, const void* data, size_t n) {
    const auto* b = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < n; ++i) {
        h ^= b[i];
        h *= 1099511628211ULL;
    }
}

}  // namespace

glm::dvec2 CarPiece::pos(double s) const {
    if (kind == Kind::Lane || kind == Kind::Straight) return a + (b - a) * (length > 0 ? s / length : 0.0);
    const double ang = angle0 + sweep * (s / length);
    return center + radius * glm::dvec2(std::cos(ang), std::sin(ang));
}

glm::dvec2 CarPiece::dir(double s) const {
    if (kind == Kind::Lane || kind == Kind::Straight) return glm::normalize(b - a);
    // 圆上一点 C + R(cos θ, sin θ)，θ 随 s 线性变：切线 ∝ (−sin θ, cos θ)·sign(sweep)
    const double ang = angle0 + sweep * (s / length);
    const double sg = sweep > 0 ? 1.0 : -1.0;
    return glm::dvec2(-std::sin(ang), std::cos(ang)) * sg;
}

double idmAccel(double v, double v0, double gap, double dv, const CarParams& p) {
    // 自由项 1 − (v/v0)⁴：没有障碍时以 aMax 起步、接近 v0 时平滑收住。
    // 交互项 (s*/gap)²：期望间距 s* 比实际间距大就刹车；s* 里 v·T 是「保持 T 秒的车距」，
    // v·dv/(2√(a·b)) 是「快速接近时提前刹」，保证正常情况下减速度不超过 b 太多
    const double free = 1.0 - std::pow(std::max(0.0, v) / std::max(0.1, v0), 4.0);
    if (!(gap < kInf)) return p.aMax * free;
    const double sStar = p.s0 + std::max(0.0, v * p.timeGap + v * dv / (2.0 * std::sqrt(p.aMax * p.bComf)));
    const double g = std::max(gap, 0.01);
    return p.aMax * (free - (sStar / g) * (sStar / g));
}

void CarTraffic::build(const CityLayout& city, const TrafficLights& lights, const CarParams& p, std::uint64_t seed,
                       const glm::dvec2& playerStart) {
    m_p = p;
    m_pieces.clear();
    m_cars.clear();
    if (!p.enabled) return;

    // ---- 1. 路段车道：每段大路两个方向各一条 ----
    std::map<std::pair<int, int>, int> laneOf;  // (从哪个路口, 到哪个路口) → 车道
    for (const CityRoad& road : city.roads) {
        if (road.cls != RoadClass::Major) continue;
        for (int k = 0; k < 2; ++k) {
            const int f = k == 0 ? road.from : road.to, t = k == 0 ? road.to : road.from;
            const glm::dvec2 pf = city.points[static_cast<size_t>(f)].pos, pt = city.points[static_cast<size_t>(t)].pos;
            const glm::dvec2 n = glm::normalize(pt - pf), r = rightOf(n);
            CarPiece L;
            L.kind = CarPiece::Kind::Lane;
            L.a = pf + n * halfAlong(city, f, n) + r * p.laneOffset;
            L.b = pt - n * halfAlong(city, t, n) + r * p.laneOffset;
            L.length = glm::length(L.b - L.a);
            L.junctionTo = t;
            for (size_t ai = 0; ai < lights.approaches().size(); ++ai) {
                const Approach& ap = lights.approaches()[ai];
                if (lights.lights()[static_cast<size_t>(ap.light)].point == t && glm::dot(ap.n, n) > 0.99) {
                    L.approach = static_cast<int>(ai);
                    L.stopS = glm::dot(ap.stop - L.a, n);
                }
            }
            laneOf[{f, t}] = static_cast<int>(m_pieces.size());
            m_pieces.push_back(L);
        }
    }

    // ---- 2. 路口里的连接段 ----
    const size_t laneCount = m_pieces.size();
    for (size_t li = 0; li < laneCount; ++li) {
        const CarPiece lane = m_pieces[li];  // 复制：下面会往 m_pieces 里加
        const int J = lane.junctionTo;
        const CityPoint& jp = city.points[static_cast<size_t>(J)];
        const glm::dvec2 nIn = lane.dir(0.0), rIn = rightOf(nIn);
        const bool majorMajor = lineClass(jp.gi) == RoadClass::Major && lineClass(jp.gj) == RoadClass::Major;
        struct Opt { int out; CarPiece::Kind kind; };
        std::vector<Opt> straight, right, left;
        for (const auto& [key, out] : laneOf) {
            if (key.first != J) continue;
            const glm::dvec2 nOut = m_pieces[static_cast<size_t>(out)].dir(0.0);
            if (glm::dot(nOut, nIn) > 0.99) straight.push_back({out, CarPiece::Kind::Straight});
            else if (glm::dot(nOut, rIn) > 0.99) right.push_back({out, CarPiece::Kind::Right});
            else if (glm::dot(nOut, rIn) < -0.99) left.push_back({out, CarPiece::Kind::Left});
            // 掉头不连
        }
        // D060 ④：大路 × 大路直行或右转；大路 × 小路只直行；都没有（四角 L 形弯）才左转
        std::vector<Opt> allowed = straight;
        if (majorMajor) allowed.insert(allowed.end(), right.begin(), right.end());
        if (allowed.empty()) allowed = right.empty() ? left : right;
        for (const Opt& o : allowed) {
            const CarPiece& outL = m_pieces[static_cast<size_t>(o.out)];
            CarPiece C;
            C.kind = o.kind;
            C.from = static_cast<int>(li);
            C.to = o.out;
            C.junction = J;
            C.axis = std::abs(nIn.x) > 0.5 ? LightAxis::X : LightAxis::Z;
            C.corner = (jp.gi == 0 || jp.gi == kLines - 1) && (jp.gj == 0 || jp.gj == kLines - 1);
            const glm::dvec2 pIn = lane.b, pOut = outL.a;
            if (o.kind == CarPiece::Kind::Straight) {
                C.a = pIn;
                C.b = pOut;
                C.length = glm::length(pOut - pIn);
            } else {
                // 转 90°：圆心在过入口、垂直于进入方向的直线上，也在过出口、垂直于出去方向的直线上
                const glm::dvec2 nOut = outL.dir(0.0);
                const double along = glm::dot(pOut - pIn, nOut);
                C.center = pIn + nOut * along;
                C.radius = std::abs(along);
                C.angle0 = std::atan2(pIn.y - C.center.y, pIn.x - C.center.x);
                double a1 = std::atan2(pOut.y - C.center.y, pOut.x - C.center.x);
                double sw = a1 - C.angle0;
                while (sw > kPi) sw -= 2.0 * kPi;
                while (sw <= -kPi) sw += 2.0 * kPi;
                C.sweep = sw;
                C.length = C.radius * std::abs(sw);
            }
            m_pieces[li].outs.push_back(static_cast<int>(m_pieces.size()));
            m_pieces.push_back(C);
        }
    }

    // ---- 3. 撒车 ----
    core::Pcg32 rng(seed, 58);
    std::vector<int> lanes;
    for (size_t i = 0; i < laneCount; ++i) lanes.push_back(static_cast<int>(i));
    if (lanes.empty()) return;
    for (int tries = 0; tries < p.count * 200 && static_cast<int>(m_cars.size()) < p.count; ++tries) {
        const int li = lanes[rng.below(static_cast<std::uint32_t>(lanes.size()))];
        const double u = rng.uniform();
        const CarPiece& L = m_pieces[static_cast<size_t>(li)];
        if (L.length < 2.0 * p.lengthM) continue;
        const double s = p.lengthM + u * (L.length - 2.0 * p.lengthM);
        if (glm::length(L.pos(s) - playerStart) < p.playerClear) continue;
        // 停止线前 25 m 内不撒：开局就以巡航车速冲到红灯前，刹不住
        if (L.approach >= 0 && s + 0.5 * p.lengthM > L.stopS - 25.0) continue;
        bool ok = true;
        for (const Car& o : m_cars) ok = ok && !(o.piece == li && std::abs(o.s - s) < p.spawnGap);
        if (!ok) continue;
        Car c;
        c.id = static_cast<int>(m_cars.size());
        c.piece = li;
        c.s = s;
        c.rng.reseed(seed, 1000 + static_cast<std::uint64_t>(c.id));
        c.v0 = c.rng.range(p.vMinKmh, p.vMaxKmh) / 3.6;
        c.v = c.v0;
        c.color = static_cast<int>(c.rng.below(8));
        chooseNext(c);
        m_cars.push_back(c);
    }
}

void CarTraffic::chooseNext(Car& c) {
    const CarPiece& L = m_pieces[static_cast<size_t>(c.piece)];
    c.nextConn = -1;
    if (L.outs.empty()) return;
    if (L.outs.size() == 1) {
        c.nextConn = L.outs[0];
        return;
    }
    // 有直行也有右转：按概率选（每辆车自己的随机数流）
    const double u = c.rng.uniform();
    int straight = -1, other = -1;
    for (int o : L.outs) (m_pieces[static_cast<size_t>(o)].kind == CarPiece::Kind::Straight ? straight : other) = o;
    c.nextConn = (straight >= 0 && (u < m_p.straightProb || other < 0)) ? straight : other;
}

Obb2 CarTraffic::carObb(const Car& c) const {
    const glm::dvec2 d = carDir(c);
    Obb2 b;
    b.center = carPos(c);
    b.u = d;
    b.v = rightOf(d);
    b.halfU = 0.5 * m_p.lengthM;
    b.halfV = 0.5 * m_p.widthM;
    return b;
}

void CarTraffic::movers(std::vector<MovingObb>& out) const {
    out.clear();
    for (const Car& c : m_cars) {
        MovingObb m;
        m.box = carObb(c);
        m.vel = carDir(c) * c.v;
        m.mass = m_p.mass;
        m.id = c.id;
        out.push_back(m);
    }
}

std::uint64_t CarTraffic::hash() const {
    std::uint64_t h = 1469598103934665603ULL;
    for (const Car& c : m_cars) {
        fnv(h, &c.piece, sizeof(c.piece));
        fnv(h, &c.s, sizeof(c.s));
        fnv(h, &c.v, sizeof(c.v));
    }
    return h;
}

bool CarTraffic::junctionBusy(int junction, LightAxis axis, int exceptCar, bool committed) const {
    for (const Car& o : m_cars) {
        if (o.id == exceptCar) continue;
        const CarPiece& P = m_pieces[static_cast<size_t>(o.piece)];
        if (!P.isLane()) {
            if (P.junction == junction && P.axis != axis) return true;  // 已经在路口里
            continue;
        }
        // 「抢了黄灯」的车：已经越过自己的停止线（没有灯时：离路口边不到 2 m）、下一步就进这个路口
        if (!committed || P.junctionTo != junction || o.nextConn < 0) continue;
        const CarPiece& C = m_pieces[static_cast<size_t>(o.nextConn)];
        const double front = o.s + 0.5 * m_p.lengthM;
        const double gate = P.approach >= 0 ? P.stopS : P.length - 2.0;
        if (C.axis != axis && front > gate) return true;
    }
    return false;
}

// 车的路线：当前这段，再往后最多两段（路段车道 → 打算走的连接段 → 出去的车道；或者连接段 → 出去的车道）
namespace {
struct Route {
    int piece[3] = {-1, -1, -1};
    double startDist[3] = {0, 0, 0};  // 每段的起点离车中心多远（沿路线）
    int n = 0;
};
Route routeOf(const Car& c, const std::vector<CarPiece>& pieces) {
    Route r;
    r.piece[0] = c.piece;
    r.startDist[0] = -c.s;
    r.n = 1;
    const CarPiece& P = pieces[static_cast<size_t>(c.piece)];
    int next = P.isLane() ? c.nextConn : P.to;
    double d = P.length - c.s;
    while (next >= 0 && r.n < 3) {
        r.piece[r.n] = next;
        r.startDist[r.n] = d;
        ++r.n;
        const CarPiece& Q = pieces[static_cast<size_t>(next)];
        d += Q.length;
        next = Q.isLane() ? -1 : Q.to;  // 再往后要等到了那条车道才决定
    }
    return r;
}
}  // namespace

double CarTraffic::gapToLeader(const Car& c, double& leaderV) const {
    const Route r = routeOf(c, m_pieces);
    double best = kInf;
    for (const Car& o : m_cars) {
        if (o.id == c.id) continue;
        for (int k = 0; k < r.n; ++k) {
            if (o.piece != r.piece[k]) continue;
            const double centerDist = r.startDist[k] + o.s;  // 前车中心离自己中心多远
            if (centerDist <= 0.0) continue;                 // 在自己后面
            const double gap = centerDist - m_p.lengthM;     // 前保险杠到对方后保险杠
            if (centerDist <= m_p.lookahead + m_p.lengthM && gap < best) {
                best = gap;
                leaderV = o.v;
            }
        }
    }
    return best;
}

double CarTraffic::gapToPlayer(const Car& c, const PlayerView& pl, double& plV) const {
    if (!pl.present) return kInf;
    const Route r = routeOf(c, m_pieces);
    const double half = 0.5 * m_p.widthM + 0.3;  // 车道带的半宽：车宽一半 + 0.3 m 余量
    // 沿路线每 1 m 取一个点（从前保险杠开始），看玩家的 OBB 离这个点是不是在半宽以内
    for (double d = 0.0; d <= m_p.playerLook; d += 1.0) {
        const double along = 0.5 * m_p.lengthM + d;  // 离车中心多远
        int k = r.n - 1;
        while (k > 0 && r.startDist[k] > along) --k;
        const CarPiece& P = m_pieces[static_cast<size_t>(r.piece[k])];
        const double s = along - r.startDist[k];
        if (s > P.length) break;  // 路线到头了
        const glm::dvec2 q = P.pos(s);
        const glm::dvec2 rel = q - pl.box.center;
        const double ex = std::max(0.0, std::abs(glm::dot(rel, pl.box.u)) - pl.box.halfU);
        const double ey = std::max(0.0, std::abs(glm::dot(rel, pl.box.v)) - pl.box.halfV);
        if (ex * ex + ey * ey <= half * half) {
            plV = glm::dot(pl.vel, P.dir(s));
            return d;
        }
    }
    return kInf;
}

bool CarTraffic::routePoint(const Car& c, double along, glm::dvec2& pos) const {
    const Route r = routeOf(c, m_pieces);
    if (along < r.startDist[0]) {
        // 在这一段起点之前（车尾还没完全进这一段）：沿这一段的起点方向往回外推，够用
        const CarPiece& P = m_pieces[static_cast<size_t>(r.piece[0])];
        pos = P.pos(0.0) + P.dir(0.0) * (along - r.startDist[0]);
        return true;
    }
    int k = r.n - 1;
    while (k > 0 && r.startDist[k] > along) --k;
    const CarPiece& P = m_pieces[static_cast<size_t>(r.piece[k])];
    const double s = along - r.startDist[k];
    if (s > P.length) return false;
    pos = P.pos(s);
    return true;
}

void CarTraffic::step(double dt, double t, const TrafficLights& lights, const PlayerView& player, const ExtraGap* extra) {
    const CarParams& p = m_p;
    for (Car& c : m_cars) {
        double a = 0.0;
        if (c.hitTimer > 0.0) {
            // 撞了玩家：刹停，停够 hitStopS 秒
            c.hitTimer = std::max(0.0, c.hitTimer - dt);
            a = -p.brakeMax;
        } else {
            const CarPiece& P = m_pieces[static_cast<size_t>(c.piece)];
            const double front = c.s + 0.5 * p.lengthM;
            double v0 = c.v0;
            double best = kInf;  // 各障碍算出的加速度取最小
            auto consider = [&](double gap, double vLead) {
                best = std::min(best, idmAccel(c.v, v0, gap, c.v - vLead, p));
            };

            // 弯道限速：离弯道起点 d 时，v0 ≤ √(v_turn² + 2·b·d)，用舒适减速度正好在弯口降到 v_turn
            if (P.isLane() && c.nextConn >= 0) {
                const CarPiece& C = m_pieces[static_cast<size_t>(c.nextConn)];
                if (C.radius > 0.0) {
                    const double vT = std::sqrt(p.turnLat * C.radius);
                    v0 = std::min(v0, std::sqrt(vT * vT + 2.0 * p.bComf * std::max(0.0, P.length - front)));
                }
            } else if (!P.isLane() && P.radius > 0.0) {
                v0 = std::min(v0, std::sqrt(p.turnLat * P.radius));
            }

            // ① 前车
            double leadV = 0.0;
            const double gLead = gapToLeader(c, leadV);
            if (gLead < kInf) consider(gLead, leadV);

            // ② 红绿灯（D060 ⑤）。停止线当成一辆停着的车：间距按 s0 算，所以把它往前挪 s0 − stopGap
            if (P.isLane() && P.approach >= 0) {
                const double gStop = P.stopS - front;
                if (gStop > 0.0) {
                    const LightColor col = lights.phase(P.approach, t).color;
                    if (col == LightColor::Green) c.yellow = 0;
                    else if (col == LightColor::Yellow && c.yellow == 0)
                        c.yellow = (c.v * c.v / (2.0 * p.yellowDecel) <= gStop) ? 1 : 2;  // 停得住就停
                    const bool stop = (col == LightColor::Red && c.yellow != 2) || (col == LightColor::Yellow && c.yellow == 1);
                    if (stop) consider(gStop - p.stopGap + p.s0, 0.0);
                }
            }

            // ③ 路口入口：横向有车在路口里就不进（D060 ⑤；T015 没有全红间隔，黄灯尾巴上的车可能还没出去）。
            //   还在停止线前：横向车已经在路口里，或者已经越过它自己的停止线，都要等，停在线前；
            //   已经过了停止线、还没进路口：只让已经在路口里的车，停在路口边（两边都越线时谁也不等谁，不会互相卡死）。
            //   四角的 L 形弯两个方向的路线不相交，不用等
            if (P.isLane() && c.nextConn >= 0) {
                const CarPiece& C = m_pieces[static_cast<size_t>(c.nextConn)];
                if (!C.corner) {
                    const double gLine = (P.approach >= 0 ? P.stopS : P.length - 2.0) - front;
                    const double gBox = P.length - front;
                    if (gLine > 0.0 && gLine < 30.0 && junctionBusy(C.junction, C.axis, c.id, true))
                        consider(gLine - p.stopGap + p.s0, 0.0);
                    else if (gLine <= 0.0 && gBox > 0.0 && junctionBusy(C.junction, C.axis, c.id, false))
                        consider(gBox - 0.2 + p.s0, 0.0);
                }
            }

            // ④ 玩家挡在路线上：持续 reactS 秒以后才当成障碍（反应时间，D060 ⑥）
            double plV = 0.0;
            const double gPl = gapToPlayer(c, player, plV);
            if (gPl < kInf) {
                c.seenPlayer += dt;
                if (c.seenPlayer >= p.reactS) consider(gPl, std::max(0.0, plV));
            } else {
                c.seenPlayer = 0.0;
            }

            // ⑤ 别的模块要车让的（T018：骑手群的让行规则判给车让的冲突点）。没有反应时间：
            //    冲突点是双方往前预测出来的，车停得住才会判给车让（docs/algorithms/car-following.md「让行」）
            if (extra != nullptr) {
                const double gX = (*extra)(c);
                if (gX < kInf) consider(gX, 0.0);
            }

            a = best < kInf ? best : idmAccel(c.v, v0, kInf, 0.0, p);
            a = std::clamp(a, -p.brakeMax, p.aMax);
        }

        // 前进：先更新车速再走（半隐式欧拉），车速不为负
        const double vNew = std::max(0.0, c.v + a * dt);
        c.accel = (vNew - c.v) / dt;
        c.v = vNew;
        const double ds = c.v * dt;
        c.s += ds;
        c.travelled += ds;
        // 走过了这一段的终点：进下一段，多出来的长度带过去
        for (int guard = 0; guard < 4; ++guard) {
            const CarPiece& P = m_pieces[static_cast<size_t>(c.piece)];
            if (c.s <= P.length) break;
            const int next = P.isLane() ? c.nextConn : P.to;
            if (next < 0) {
                c.s = P.length;
                c.v = 0.0;
                break;
            }
            c.s -= P.length;
            c.piece = next;
            if (!m_pieces[static_cast<size_t>(next)].isLane()) {
                c.yellow = 0;  // 进了路口，上一条车道的黄灯决定作废
            } else {
                chooseNext(c);
            }
        }
    }
}

void CarTraffic::onHit(int carId) {
    if (carId < 0 || carId >= static_cast<int>(m_cars.size())) return;
    m_cars[static_cast<size_t>(carId)].hitTimer = m_p.hitStopS;
}

}  // namespace ride
