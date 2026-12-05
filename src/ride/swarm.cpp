#include "ride/swarm.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ride {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr std::uint64_t kStream = 61;   // 57 灯、58 车、59/60 杂物（T015–T017）
constexpr double kTeleport = 1.0;       // 一步移动超过它算瞬移（R、Enter），不触发
constexpr double kAheadMax = 150.0;     // 往前找停止线的距离 m
constexpr double kMinCos = 0.8660254;   // 车头和来车方向夹角 ≤ 30° 才触发
constexpr int kMaxRiders = 9;           // 子流每次固定抽 kMaxRiders 份（和 countMax 无关）

glm::dvec2 rightOf(const glm::dvec2& d) { return {-d.y, d.x}; }

void fnv(std::uint64_t& h, const void* data, size_t n) {
    const auto* b = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < n; ++i) {
        h ^= b[i];
        h *= 1099511628211ULL;
    }
}

// 点 q 到 OBB 的距离（在盒子里为 0）
double distToObb(const glm::dvec2& q, const Obb2& b) {
    const glm::dvec2 rel = q - b.center;
    const double ex = std::max(0.0, std::abs(glm::dot(rel, b.u)) - b.halfU);
    const double ey = std::max(0.0, std::abs(glm::dot(rel, b.v)) - b.halfV);
    return std::sqrt(ex * ex + ey * ey);
}

// IDM（同 cars.cpp idmAccel，参数用骑手自己的）
double idm(double v, double v0, double gap, double dv, const SwarmParams& p) {
    CarParams c;
    c.aMax = p.aMax;
    c.bComf = p.bComf;
    c.s0 = p.s0;
    c.timeGap = p.timeGap;
    return idmAccel(v, v0, gap, dv, c);
}

}  // namespace

bool outOfView(const glm::dvec2& q, const glm::dvec2& playerPos, const glm::dvec2& fwd, double camBack,
               double halfAngleRad) {
    const glm::dvec2 cam = playerPos - fwd * camBack;
    const glm::dvec2 rel = q - cam;
    const double along = glm::dot(rel, fwd);
    const double side = std::abs(glm::dot(rel, rightOf(fwd)));
    if (along <= 0.0) return true;  // 在相机后面
    return std::atan2(side, along) > halfAngleRad;
}

const char* triggerResultName(TriggerResult r) {
    switch (r) {
        case TriggerResult::None: return "还没掷过";
        case TriggerResult::Spawned: return "出了";
        case TriggerResult::Disabled: return "关着";
        case TriggerResult::Dice: return "骰子没中";
        case TriggerResult::Cooldown: return "冷却中";
        case TriggerResult::TooSlow: return "玩家太慢";
        case TriggerResult::NotGreen: return "不是绿灯";
        case TriggerResult::Angle: return "车头偏了";
        case TriggerResult::NoTime: return "绿灯不够";
        case TriggerResult::NoPath: return "没有路线";
    }
    return "?";
}

void RiderSwarm::build(const CityLayout& city, const SwarmParams& p, std::uint64_t seed) {
    m_p = p;
    m_majorW = city.params.majorW;
    // 路口表：和 TrafficLights 摆停止线的规则一样，只是不管有没有灯（D074）
    m_juncs.clear();
    for (size_t pi = 0; pi < city.points.size(); ++pi) {
        const CityPoint& pt = city.points[pi];
        if (pt.kind != CityPoint::Kind::Intersection) continue;
        const double hx = 0.5 * lineWidth(city.params, pt.gi), hz = 0.5 * lineWidth(city.params, pt.gj);
        const struct { glm::dvec2 n; bool exists; } dirs[4] = {
            {{0.0, -1.0}, pt.gj < kLines - 1}, {{0.0, 1.0}, pt.gj > 0},
            {{-1.0, 0.0}, pt.gi < kLines - 1}, {{1.0, 0.0}, pt.gi > 0}};
        for (const auto& d : dirs) {
            if (!d.exists) continue;
            Junc j;
            j.point = static_cast<int>(pi);
            j.center = pt.pos;
            j.n = d.n;
            const bool alongX = d.n.x != 0.0;
            j.halfAlong = alongX ? hx : hz;
            j.halfW = alongX ? hz : hx;
            m_juncs.push_back(j);
        }
    }
    m_rng.reseed(seed, kStream);
    m_nextUid = 0;
    m_nextSwarm = 0;
    m_events = 0;
    m_rolls = 0;
    m_last = TriggerLog{};
    clear();
}

void RiderSwarm::clear() {
    m_riders.clear();
    m_swarms.clear();
    m_decisions.clear();
    m_cooldownUntil = -1e9;
    m_trackJunc = -1;
    m_hasPrev = false;
}

const Swarm* RiderSwarm::swarmOf(const Rider& r) const {
    for (const Swarm& s : m_swarms)
        if (s.id == r.swarm) return &s;
    return nullptr;
}

glm::dvec2 RiderSwarm::riderPos(const Rider& r) const {
    const Swarm* s = swarmOf(r);
    return s ? s->center + s->dir * r.x + s->right * r.lat : glm::dvec2(0.0);
}

glm::dvec2 RiderSwarm::riderDir(const Rider& r) const {
    const Swarm* s = swarmOf(r);
    return s ? s->dir : glm::dvec2(1.0, 0.0);
}

Obb2 RiderSwarm::riderObb(const Rider& r) const {
    Obb2 b;
    b.center = riderPos(r);
    b.u = riderDir(r);
    b.v = rightOf(b.u);
    b.halfU = 0.5 * m_p.lengthM;
    b.halfV = 0.5 * m_p.widthM;
    return b;
}

void RiderSwarm::appendMovers(std::vector<MovingObb>& out) const {
    for (const Rider& r : m_riders) {
        MovingObb m;
        m.box = riderObb(r);
        m.vel = m.box.u * r.v;
        m.mass = m_p.mass;
        m.id = kIdBase + r.uid;
        m.crashByDv = true;
        out.push_back(m);
    }
}

void RiderSwarm::onHit(int uid, const glm::dvec2& playerDv, double playerMass) {
    for (Rider& r : m_riders) {
        if (r.uid != uid) continue;
        r.hitTimer = m_p.hitStopS;
        if (playerMass > 0.0) {
            // 骑手碰前的速度 v·d，碰后 = 碰前 − (m玩家 / m骑手)·Δv玩家（动量守恒）；只留沿 d 的分量。
            // 不这样做的话，骑手撞玩家侧面时碰后还按原速往前骑，下一步又顶着玩家走（「贴着」分支把玩家的法向速度
            // 抬到骑手的速度），玩家被推出去好几米（D074 以后玩家闯红灯被横穿的骑手撞，这种情形很常见）
            const glm::dvec2 d = riderDir(r);
            const glm::dvec2 after = d * r.v - playerDv * (playerMass / m_p.mass);
            r.v = std::clamp(glm::dot(after, d), 0.0, r.v);
        }
    }
}

std::uint64_t RiderSwarm::hash() const {
    std::uint64_t h = 1469598103934665603ULL;
    for (const Rider& r : m_riders) {
        fnv(h, &r.uid, sizeof(r.uid));
        fnv(h, &r.x, sizeof(r.x));
        fnv(h, &r.v, sizeof(r.v));
    }
    return h;
}

// ---------------------------------------------------------------------------------------------
// 让行（T018 计划 §4）：一对（骑手，汽车），双方用同一个函数。
//   ① 沿车的路线每 0.5 m 取一个点（从车尾到前方 40 m），找出离骑手那条直线足够近（横向 < 车半宽 + 骑手半宽 + 余量）、
//      而且骑手还没骑过去的那一段 = 冲突区。车的路线上它是 [xa, xb]（相对车前保险杠），骑手路线上是 [sa, sb]。
//   ② 两边各自按现在的车速算「车身占着冲突区」的时间窗；两个窗口在 yieldHorizonS 之内有重叠 → 冲突。
//      骑手的车速按至少 1 m/s 预测（停下来让车的骑手也要算「它马上要走」，不然一停下冲突就消失、又冲出去）。
//   ③ 谁让：车到冲突区入口的距离 > v² / (2·舒适减速度) + 0.5 m → 车停得住 → 车让；否则骑手让。
//      余量不能大：车停在停止线等红灯时离骑手路线只有 1.5 m 左右，余量 2 m 会让车一起步就被判成「停不住」（单元测试 A3 抓到）。
//      两边的车速都按至少 1 m/s 预测（被撞停着的除外）：停着的车、停着让车的骑手，也算「马上要走」。
RiderSwarm::Cross RiderSwarm::cross(const CarTraffic& cars, const Car& c, const Rider& r) const {
    Cross out;
    const Swarm* sw = swarmOf(r);
    if (!sw) return out;
    const CarParams& cp = cars.params();
    const glm::dvec2 cpos = cars.carPos(c);
    const glm::dvec2 rpos = sw->center + sw->dir * r.x + sw->right * r.lat;
    if (glm::length(cpos - rpos) > 80.0) return out;

    const double m = m_p.yieldMarginM;
    const double lateralLimit = 0.5 * cp.widthM + 0.5 * m_p.widthM + m;
    const double rearX = r.x - 0.5 * m_p.lengthM;
    double xa = 0.0, xb = 0.0, sqMin = 0.0, sqMax = 0.0;
    bool found = false;
    constexpr double kStep = 0.5;
    for (double x = -cp.lengthM; x <= 40.0; x += kStep) {
        glm::dvec2 q;
        if (!cars.routePoint(c, 0.5 * cp.lengthM + x, q)) break;
        const glm::dvec2 rel = q - sw->center;
        const double lat = glm::dot(rel, sw->right);
        const double sq = glm::dot(rel, sw->dir);
        const bool in = std::abs(lat - r.lat) <= lateralLimit && sq + 0.5 * cp.widthM + m >= rearX;
        if (in) {
            if (!found) {
                found = true;
                xa = xb = x;
                sqMin = sqMax = sq;
            } else {
                xb = x;
                sqMin = std::min(sqMin, sq);
                sqMax = std::max(sqMax, sq);
            }
        } else if (found) {
            break;  // 只看第一段冲突区
        }
    }
    if (!found) return out;

    // 车的时间窗：车身覆盖路线上 [front − L, front]，front 以车速 v 前进
    // 车的速度也按至少 1 m/s 预测（被撞停着的除外）：停在骑手路线边上的车也算冲突，由「停得住」决定谁让。
    // 不这样的话，停着的车不算冲突，骑手先骑进去，车一起步离得太近、判成「停不住」，就叠在一起了（单元测试 A3 抓到）
    const double v = c.v;
    const double vp = c.hitTimer > 0.0 ? v : std::max(v, 1.0);
    double cin = 0.0, cout = 0.0;
    const bool carInNow = xa <= 0.0 && xb >= -cp.lengthM;
    if (carInNow) {
        cin = 0.0;
        cout = vp > 0.05 ? (xb + cp.lengthM) / vp : kInf;
    } else if (vp > 0.05 && xa > 0.0) {
        cin = xa / vp;
        cout = (xb + cp.lengthM) / vp;
    } else {
        return out;  // 冲突区在车后面，或者被撞停着的车不在冲突区里
    }
    // 骑手的时间窗：车身覆盖 [x − l/2, x + l/2]
    const double sa = sqMin - 0.5 * cp.widthM - m, sb = sqMax + 0.5 * cp.widthM + m;
    const double front = r.x + 0.5 * m_p.lengthM;
    const double vr = r.hitTimer > 0.0 ? r.v : std::max(r.v, 1.0);
    double rin = 0.0, rout = 0.0;
    if (front >= sa && rearX <= sb) {
        rin = 0.0;
        rout = vr > 0.05 ? (sb - rearX) / vr : kInf;
    } else if (vr > 0.05 && front < sa) {
        rin = (sa - front) / vr;
        rout = (sb - rearX) / vr;
    } else {
        return out;
    }
    constexpr double kBuf = 0.3;  // s：两个时间窗之间至少空这么多才算不冲突
    const bool overlap = cin < rout + kBuf && rin < cout + kBuf;
    if (!overlap || std::max(cin, rin) - kBuf > m_p.yieldHorizonS) return out;

    out.conflict = true;
    out.carGap = xa;
    out.riderGap = sa - front;
    out.carCanStop = xa > v * v / (2.0 * cp.bComf) + 0.5;
    return out;
}

bool RiderSwarm::carYields(int uid, int carId, bool fallback) const {
    for (const Decision& d : m_decisions)
        if (d.uid == uid && d.car == carId) return d.carYields;
    return fallback;
}

double RiderSwarm::carGap(const CarTraffic& cars, const Car& c) const {
    double best = kInf;
    for (const Rider& r : m_riders) {
        const Cross x = cross(cars, c, r);
        if (!x.conflict || !carYields(r.uid, c.id, x.carCanStop)) continue;
        if (x.carGap > 0.0) best = std::min(best, x.carGap - 0.3);
    }
    return best;
}

// ---------------------------------------------------------------------------------------------
void RiderSwarm::step(double dt, const PlayerView& player, const glm::dvec2& playerPos, const glm::dvec2& playerFwd,
                      const CarTraffic* cars) {
    if (m_riders.empty()) return;
    const SwarmParams& p = m_p;
    for (Decision& d : m_decisions) d.seen = false;

    // ① 加速度（全部用这一步开始时的位置算，再一起前进：更新顺序不影响结果）
    std::vector<double> acc(m_riders.size(), 0.0);
    for (size_t i = 0; i < m_riders.size(); ++i) {
        Rider& r = m_riders[i];
        if (r.hitTimer > 0.0) {
            // 逐步减 dt 会留下 1e-15 量级的尾巴（2 s = 240 × 1/120 不能精确表示），不清掉会多刹一步
            r.hitTimer = r.hitTimer - dt > 1e-9 ? r.hitTimer - dt : 0.0;
            acc[i] = -p.brakeMax;
            continue;
        }
        double best = kInf;
        auto consider = [&](double gap, double vLead) { best = std::min(best, idm(r.v, r.v0, gap, r.v - vLead, p)); };
        // 同一列的前车
        double lead = kInf, leadV = 0.0;
        for (const Rider& o : m_riders) {
            if (o.uid == r.uid || o.swarm != r.swarm || o.col != r.col || o.x <= r.x) continue;
            const double g = o.x - r.x - p.lengthM;
            if (g < lead) {
                lead = g;
                leadV = o.v;
            }
        }
        if (lead < kInf) consider(lead, leadV);
        // 挡在前面的玩家（反应 reactS 秒）
        const Swarm* sw = swarmOf(r);
        double gPl = kInf, plV = 0.0;
        if (player.present && sw) {
            for (double d = 0.0; d <= p.playerLook; d += 0.5) {
                const glm::dvec2 q = sw->center + sw->dir * (r.x + 0.5 * p.lengthM + d) + sw->right * r.lat;
                if (distToObb(q, player.box) <= 0.5 * p.widthM + 0.2) {
                    gPl = d;
                    plV = glm::dot(player.vel, sw->dir);
                    break;
                }
            }
        }
        if (gPl < kInf) {
            r.seenPlayer += dt;
            if (r.seenPlayer >= p.reactS) consider(gPl, std::max(0.0, plV));
        } else {
            r.seenPlayer = 0.0;
        }
        // 汽车：让行规则判给骑手让的，停在冲突区前
        if (cars) {
            for (const Car& c : cars->cars()) {
                const Cross x = cross(*cars, c, r);
                if (!x.conflict) continue;
                bool carY = x.carCanStop;
                bool known = false;
                for (Decision& d : m_decisions) {
                    if (d.uid == r.uid && d.car == c.id) {
                        d.seen = true;
                        carY = d.carYields;
                        known = true;
                    }
                }
                if (!known) m_decisions.push_back({r.uid, c.id, carY, true});
                if (!carY && x.riderGap > 0.0) consider(x.riderGap, 0.0);
            }
        }
        double a = best < kInf ? best : idm(r.v, r.v0, kInf, 0.0, p);
        acc[i] = std::clamp(a, -p.brakeMax, p.aMax);
    }
    // 冲突消失了的决定删掉（下次再冲突重新判）
    m_decisions.erase(std::remove_if(m_decisions.begin(), m_decisions.end(), [](const Decision& d) { return !d.seen; }),
                      m_decisions.end());

    // ② 前进（半隐式欧拉，车速不为负）
    for (size_t i = 0; i < m_riders.size(); ++i) {
        Rider& r = m_riders[i];
        const double vNew = std::max(0.0, r.v + acc[i] * dt);
        r.accel = (vNew - r.v) / dt;
        r.v = vNew;
        r.x += r.v * dt;
        r.travelled += r.v * dt;
        r.stallS = r.v < 0.1 ? r.stallS + dt : 0.0;
    }

    // ③ 消失：过了 P 足够远并且看不到；或者过了 P 很远；或者堵住太久并且看不到
    const double halfAng = p.viewHalfDeg * kPi / 180.0;
    auto hidden = [&](const Rider& r) {
        const Obb2 b = riderObb(r);
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2) {
                const glm::dvec2 q = b.center + b.u * (sx * b.halfU) + b.v * (sy * b.halfV);
                if (!outOfView(q, playerPos, playerFwd, p.camBackM, halfAng)) return false;
            }
        return true;
    };
    std::vector<Rider> keep;
    keep.reserve(m_riders.size());
    for (const Rider& r : m_riders) {
        const Swarm* sw = swarmOf(r);
        const double past = sw ? r.x - sw->xP : 1e9;
        // 骑到路线终点（P 后 despawnHardM，或者前方障碍前，D076）不管看不看得到都消失
        const bool atEnd = sw ? r.x > sw->xEnd : true;
        const bool gone = atEnd || (past > p.despawnAfterM && hidden(r)) ||
                          (r.stallS > p.stallDespawnS && hidden(r));
        if (!gone) keep.push_back(r);
    }
    m_riders.swap(keep);
    m_swarms.erase(std::remove_if(m_swarms.begin(), m_swarms.end(),
                                  [&](const Swarm& s) {
                                      for (const Rider& r : m_riders)
                                          if (r.swarm == s.id) return false;
                                      return true;
                                  }),
                   m_swarms.end());
}

// ---------------------------------------------------------------------------------------------
// 触发（D070）
void RiderSwarm::checkTrigger(double t, const TrafficLights& lights, const glm::dvec2& pos, const glm::dvec2& fwd,
                              double speed, const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies) {
    const bool teleport = m_hasPrev && glm::length(pos - m_prevPos) > kTeleport;
    m_prevPos = pos;
    const bool hadPrev = m_hasPrev;
    m_hasPrev = true;
    if (!m_p.enabled) return;

    const int ji = juncAhead(pos, fwd);
    if (ji < 0) {
        m_trackJunc = -1;
        return;
    }
    const Junc& J = m_juncs[static_cast<size_t>(ji)];
    // 离横向路中线（过路口中心、垂直于来车方向）多远：沿车头方向量
    const double fn = glm::dot(fwd, J.n);
    const double dc = fn > 1e-6 ? glm::dot(J.center - pos, J.n) / fn : kInf;
    if (ji != m_trackJunc || teleport || !hadPrev) {
        m_trackJunc = ji;
        m_prevDc = dc;
        return;
    }
    const bool crossing = m_prevDc > m_p.triggerM && dc <= m_p.triggerM;
    m_prevDc = dc;
    if (!crossing) return;

    // 掷骰：固定取 9 个 32 位数（4 个 uniform 各 2 个 + 子流种子 1 个）
    ++m_rolls;
    const double uProb = m_rng.uniform();
    const double uSide = m_rng.uniform();
    const double uCount = m_rng.uniform();
    const double uCols = m_rng.uniform();
    const std::uint32_t subSeed = m_rng.next();

    const int la = lightApproachOf(lights, ji);
    TriggerLog log;
    log.approach = la;
    log.junc = ji;
    log.t = t;
    log.playerV = speed;
    auto finish = [&](TriggerResult r) {
        log.result = r;
        m_last = log;
    };
    if (uProb >= m_p.prob) return finish(TriggerResult::Dice);
    if (t < m_cooldownUntil) return finish(TriggerResult::Cooldown);
    if (speed * 3.6 < m_p.minPlayerKmh) return finish(TriggerResult::TooSlow);
    if (fn < kMinCos) return finish(TriggerResult::Angle);
    // 人数、列数按横路宽度（D074）：横路车行道宽 = 2 × 路口方块沿 n 的半边长
    const bool major = 2.0 * J.halfAlong >= m_majorW - 0.5;
    const int cMin = major ? m_p.countMin : m_p.countMinorMin, cMax = std::max(cMin, major ? m_p.countMax : m_p.countMinorMax);
    const int kMin = major ? m_p.colsMin : m_p.colsMinorMin, kMax = std::max(kMin, major ? m_p.colsMax : m_p.colsMinorMax);
    const int count = std::clamp(cMin + static_cast<int>(uCount * (cMax - cMin + 1)), cMin, cMax);
    const int cols = std::clamp(kMin + static_cast<int>(uCols * (kMax - kMin + 1)), kMin, kMax);
    const int side = uSide < 0.5 ? 0 : 1;
    // 先试骰子定的那一侧，路线不通（杂物、出地图）或绿灯不够就换另一侧
    TriggerResult fail = TriggerResult::NoPath;
    for (int k = 0; k < 2; ++k) {
        const int sd = k == 0 ? side : 1 - side;
        if (spawn(t, lights, ji, sd, pos, fwd, speed, count, cols, subSeed, statics, bodies, log, true)) {
            m_cooldownUntil = t + m_p.cooldownS;
            ++m_events;
            log.mode = m_swarms.back().mode;
            return finish(TriggerResult::Spawned);
        }
        if (log.result == TriggerResult::NoTime) fail = TriggerResult::NoTime;
    }
    finish(fail);
}

bool RiderSwarm::forceSpawn(double t, const TrafficLights& lights, int approach, int side, double D, double playerV,
                            int count, int cols, std::uint32_t subSeed, const std::vector<Aabb2>* statics,
                            const std::vector<Body2>* bodies) {
    const Approach& a = lights.approaches()[static_cast<size_t>(approach)];
    const TrafficLight& L = lights.lights()[static_cast<size_t>(a.light)];
    int ji = -1;
    for (size_t k = 0; k < m_juncs.size(); ++k)
        if (m_juncs[k].point == L.point && glm::dot(m_juncs[k].n, a.n) > 0.99) ji = static_cast<int>(k);
    if (ji < 0) return false;
    // 玩家放在来车车道上、离横向路中线 D（近似：P 在中线附近，D 只用来算生成点）
    const glm::dvec2 pos = L.center - a.n * D + a.right() * (0.5 * a.halfW);
    TriggerLog log;
    // 测试强制生成不看绿灯剩余时间
    const bool ok = spawn(t, lights, ji, side, pos, a.n, playerV, count, cols, subSeed, statics, bodies, log, false);
    if (ok) ++m_events;
    return ok;
}

bool RiderSwarm::laneFree(const Swarm& sw, double lat, double x0, double x1, double xP,
                          const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies, double& back,
                          double& front) const {
    // 沿这一列铺一条 [x0, x1] 长、骑手宽 + 0.4 m 的带子，和每个障碍做相交测试；
    // 相交的障碍投影到行进方向 d 上得到 [bmin, bmax]，在 P 后方的取最靠近 P 的末端，在 P 前方的取最靠近 P 的起点
    Obb2 band;
    band.center = sw.center + sw.dir * (0.5 * (x0 + x1)) + sw.right * lat;
    band.u = sw.dir;
    band.v = sw.right;
    band.halfU = 0.5 * (x1 - x0);
    band.halfV = 0.5 * m_p.widthM + 0.2;
    back = -kInf;
    front = kInf;
    bool ok = true;
    auto take = [&](double c, double h) {  // c：障碍中心的沿路坐标，h：投影半长
        const double bmin = c - h, bmax = c + h;
        if (bmax < xP) back = std::max(back, bmax);
        else if (bmin > xP) front = std::min(front, bmin);
        else ok = false;
    };
    Contact ct;
    if (statics)
        for (const Aabb2& b : *statics)
            if (obbVsAabb(band, b, ct)) {
                const glm::dvec2 h = b.half();
                take(glm::dot(b.center() - sw.center, sw.dir), h.x * std::abs(sw.dir.x) + h.y * std::abs(sw.dir.y));
            }
    if (bodies)
        for (const Body2& b : *bodies) {
            const Obb2 o = b.obb();
            if (obbVsObb(band, o, ct))
                take(glm::dot(o.center - sw.center, sw.dir),
                     o.halfU * std::abs(glm::dot(o.u, sw.dir)) + o.halfV * std::abs(glm::dot(o.v, sw.dir)));
        }
    return ok;
}

int RiderSwarm::juncAhead(const glm::dvec2& pos, const glm::dvec2& fwd) const {
    // 和 TrafficLights::ahead 一样的规则，入口取路口方块的边（没有停止线）
    int best = -1;
    double bestD = 0.0;
    for (size_t i = 0; i < m_juncs.size(); ++i) {
        const Junc& j = m_juncs[i];
        if (glm::dot(fwd, j.n) <= 0.3) continue;  // 车头没朝着这个路口
        const glm::dvec2 entry = j.center - j.n * j.halfAlong;
        const double d = glm::dot(entry - pos, j.n);
        if (d < 0.0 || d > kAheadMax) continue;
        if (std::abs(glm::dot(pos - entry, j.right())) > j.halfW + 0.5) continue;  // 不在这条路上
        if (best < 0 || d < bestD) {
            best = static_cast<int>(i);
            bestD = d;
        }
    }
    return best;
}

int RiderSwarm::lightApproachOf(const TrafficLights& lights, int junc) const {
    const Junc& j = m_juncs[static_cast<size_t>(junc)];
    for (const TrafficLight& L : lights.lights()) {
        if (L.point != j.point) continue;
        for (int k : L.approaches)
            if (glm::dot(lights.approaches()[static_cast<size_t>(k)].n, j.n) > 0.99) return k;
    }
    return -1;
}

bool RiderSwarm::spawn(double t, const TrafficLights& lights, int junc, int side, const glm::dvec2& pos,
                       const glm::dvec2& fwd, double playerV, int count, int cols, std::uint32_t subSeed,
                       const std::vector<Aabb2>* statics, const std::vector<Body2>* bodies, TriggerLog& log, bool checkTime) {
    const SwarmParams& p = m_p;
    const Junc& J = m_juncs[static_cast<size_t>(junc)];
    const int approach = lightApproachOf(lights, junc);
    // 横向那条路的半宽 = 路口方块沿来车方向的半边长
    const double crossHalf = J.halfAlong;
    Swarm sw;
    sw.id = m_nextSwarm;
    sw.approach = approach;
    sw.light = approach >= 0 ? lights.approaches()[static_cast<size_t>(approach)].light : -1;
    sw.junc = junc;
    sw.center = J.center;
    sw.side = side;
    // 三种情形（D074）：没灯 2；有灯时看玩家这边：绿、黄 → 0 闯红灯，红 → 1 按灯横穿
    LightPhase ph;
    if (approach < 0) {
        sw.mode = 2;
    } else {
        ph = lights.phase(approach, t);
        sw.mode = ph.color == LightColor::Red ? 1 : 0;
    }
    // 从玩家左边来 → 往玩家右边骑：d = 玩家来车方向的右手边
    sw.dir = side == 0 ? J.right() : -J.right();
    sw.right = rightOf(sw.dir);

    // 列的位置：大路上在汽车车身外侧再留 carClearM，小路从中线起；都离路缘 curbClearM
    const bool major = 2.0 * crossHalf >= m_majorW - 0.5;
    const double inner = (major ? p.carLaneOuterM : 0.0) + p.carClearM + 0.5 * p.widthM;
    const double outer = crossHalf - p.curbClearM - 0.5 * p.widthM;
    std::vector<double> lanes;
    for (int k = 0; k < 6; ++k) {
        const double lat = inner + k * p.colSpacing;
        if (lat > outer + 1e-9) break;
        lanes.push_back(lat);
    }
    if (lanes.empty()) {
        log.result = TriggerResult::NoPath;
        return false;
    }

    // 冲突点 P：玩家沿车头方向的直线和领头那一列（取中间一列）的交点
    const int nCols = std::min<int>(cols, static_cast<int>(lanes.size()));
    const double halfAng = p.viewHalfDeg * kPi / 180.0;
    // 先用中间候选列估一次 P 和 L，再按各列前后能空出多远选列（D076，见下）
    auto planX = [&](double latLead, double& xP, double& D, double& Lx) {
        const double den = glm::dot(fwd, sw.right);
        if (std::abs(den) < 1e-6) return false;
        const double u = (latLead - glm::dot(pos - sw.center, sw.right)) / den;
        if (u <= 1.0) return false;
        const glm::dvec2 P = pos + fwd * u;
        xP = glm::dot(P - sw.center, sw.dir);
        D = u;
        Lx = (D + p.camBackM) * std::tan(halfAng) + p.offscreenM;
        return true;
    };
    // 用中间候选列估一次范围，选列
    double xP0 = 0.0, D0 = 0.0, L0 = 0.0;
    if (!planX(lanes[lanes.size() / 2], xP0, D0, L0)) {
        log.result = TriggerResult::NoPath;
        return false;
    }
    // 路线要空出来的范围（D076）。原来一律要求「生成点往后 40 m 到过 P 120 m」整段没有障碍，
    // 离地图边墙不到约 120 m 的路口两侧都过不了，一单里一半的路口白白掷骰。现在按实际要占的地方算：
    //   后方：领头生成点 xP − L 再往后一个队尾（每列 ceil(人数 / 列数) 人，每人占车长 + 最大空隙，加错开 1.1 m）；
    //   前方：至少要到 P 后 despawnAfterM（过了这里、看不到就消失）；再往前有墙、楼或杂物，就把路线终点截在障碍前。
    // 中间列和领头列算出的 P 差不到 1.5 m（车头和来车方向夹角 ≤ 30°），前后各留 kMargin。
    constexpr double kMargin = 2.0;
    const double half = 0.5 * p.lengthM;
    const double xScan0 = xP0 - L0 - kMaxRiders * (p.lengthM + p.gapMax) - 10.0, xScan1 = xP0 + p.despawnHardM;
    struct Lane {
        double lat, back, front;
    };
    std::vector<Lane> free;
    for (double lat : lanes) {
        Lane ln{lat, 0.0, 0.0};
        if (!laneFree(sw, lat, xScan0, xScan1, xP0, statics, bodies, ln.back, ln.front)) continue;
        if (ln.front - half - kMargin < xP0 + p.despawnAfterM) continue;  // 过了 P 跑不出 despawnAfterM
        free.push_back(ln);
    }
    // 列数从多往少试：列少了每列人多、队尾长，后方要空得更多
    std::vector<Lane> pick;
    for (int k = std::min<int>(nCols, static_cast<int>(free.size())); k >= 1 && pick.empty(); --k) {
        const int perCol = (count + k - 1) / k;
        const double need = xP0 - L0 - 1.1 - (perCol - 1) * (p.lengthM + p.gapMax) - half - kMargin;
        for (const Lane& ln : free)
            if (ln.back <= need && static_cast<int>(pick.size()) < k) pick.push_back(ln);
        if (static_cast<int>(pick.size()) < k) pick.clear();
    }
    if (pick.empty()) {
        log.result = TriggerResult::NoPath;
        return false;
    }
    const int useCols = static_cast<int>(pick.size());
    // 用最靠里的 useCols 列（离汽车最近、最显眼；lanes 本来就是从里往外排的）
    sw.cols.clear();
    double frontMin = kInf;
    for (const Lane& ln : pick) {
        sw.cols.push_back(ln.lat);
        frontMin = std::min(frontMin, ln.front);
    }
    const int leadCol = useCols / 2;
    double xP = 0.0, D = 0.0, Lx = 0.0;
    if (!planX(sw.cols[static_cast<size_t>(leadCol)], xP, D, Lx)) {
        log.result = TriggerResult::NoPath;
        return false;
    }
    sw.xP = xP;
    sw.D = D;
    sw.L = Lx;
    sw.xEnd = std::min(xP + p.despawnHardM, frontMin - half - kMargin);
    const double vLead =
        std::clamp(playerV * Lx / std::max(D, 1.0), p.vMinKmh / 3.6, std::max(p.vMinKmh, p.vMaxKmh) / 3.6);
    sw.vLead = vLead;
    sw.tP = t + Lx / vLead;
    sw.count = count;
    log.D = D;
    log.L = Lx;
    log.vLead = vLead;

    // 排人：领头骑手在中间那一列的最前面（x = xP − L），其余按列轮流往后排。子流每次固定抽 kMaxRiders × 4 个数
    core::Pcg32 sub(subSeed, kStream);
    double gapU[kMaxRiders], stagU[kMaxRiders], jitU[kMaxRiders], colorU[kMaxRiders];
    for (int k = 0; k < kMaxRiders; ++k) {
        gapU[k] = sub.uniform();
        stagU[k] = sub.uniform();
        jitU[k] = sub.uniform();
        colorU[k] = sub.uniform();
    }
    std::vector<Rider> made;
    std::vector<double> colTail(static_cast<size_t>(useCols), kInf);  // 每列最后一个人的 x
    const double x0 = xP - Lx;
    for (int k = 0; k < count; ++k) {
        const int j = std::min(k, kMaxRiders - 1);
        Rider r;
        r.uid = m_nextUid + k;
        r.swarm = sw.id;
        r.col = (leadCol + k) % useCols;
        r.lat = sw.cols[static_cast<size_t>(r.col)];
        double& tail = colTail[static_cast<size_t>(r.col)];
        if (k == 0) {
            r.x = x0;
        } else if (tail == kInf) {
            r.x = x0 - 0.3 - 0.8 * stagU[j];  // 每列的第一个人比领头的稍微靠后
        } else {
            r.x = tail - p.lengthM - (p.gapMin + (p.gapMax - p.gapMin) * gapU[j]);
        }
        tail = r.x;
        r.v0 = k == 0 ? vLead : vLead * (1.0 + p.jitter * (2.0 * jitU[j] - 1.0));
        r.v = std::min(r.v0, vLead);  // 后面的人不比领头的快着出发（IDM 再慢慢拉开或跟上）
        r.color = static_cast<int>(colorU[j] * 6.0);
        made.push_back(r);
    }
    // 生成时必须在画面外（构造保证，这里再查一遍 4 个角）
    for (const Rider& r : made) {
        const glm::dvec2 c = sw.center + sw.dir * r.x + sw.right * r.lat;
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2) {
                const glm::dvec2 q = c + sw.dir * (sx * 0.5 * p.lengthM) + sw.right * (sy * 0.5 * p.widthM);
                if (!outOfView(q, pos, fwd, p.camBackM, halfAng)) {
                    log.result = TriggerResult::NoPath;
                    return false;
                }
            }
    }
    // 灯够不够：最后一个人的车尾离开玩家那条路（路口方块）之前，
    //   闯红灯（0）：横向一直是红灯 = 玩家这边绿 + 黄还剩的时间
    //   按灯横穿（1）：玩家这边一直是红灯 = 横向绿 + 黄还剩的时间（周期里没有全红）
    //   无灯（2）：不查
    const double xExit = J.halfW + 0.5 * p.lengthM;
    double tLast = 0.0;
    for (const Rider& r : made) tLast = std::max(tLast, (xExit - r.x) / std::max(r.v0, 0.1));
    double left = kInf;
    if (sw.mode == 0)
        left = ph.color == LightColor::Green ? ph.remain + lights.params().yellow : ph.remain;
    else if (sw.mode == 1)
        left = ph.remain;
    if (checkTime && left < tLast + 1.0) {
        log.result = TriggerResult::NoTime;
        return false;
    }

    m_nextUid += count;
    ++m_nextSwarm;
    m_swarms.push_back(sw);
    for (const Rider& r : made) m_riders.push_back(r);
    return true;
}

}  // namespace ride
