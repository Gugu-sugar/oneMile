#include "ride/city_gen.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "core/rng.h"

namespace ride {

RoadClass lineClass(int line) { return (line == 0 || line == kLines / 2 || line == kLines - 1) ? RoadClass::Major : RoadClass::Minor; }

double lineWidth(const CityParams& p, int line) { return lineClass(line) == RoadClass::Major ? p.majorW : p.minorW; }

Rect2 boundsOf(const std::vector<glm::dvec2>& poly) {
    Rect2 r;
    if (poly.empty()) return r;
    r.min = r.max = poly.front();
    for (const auto& v : poly) {
        r.min = glm::min(r.min, v);
        r.max = glm::max(r.max, v);
    }
    return r;
}

std::vector<glm::dvec2> rectPoly(const glm::dvec2& mn, const glm::dvec2& mx) {
    // 俯视（从 +Y 往下看）时 x 向右、z 向下，所以「逆时针」是 (min.x,max.z) → (max.x,max.z) → (max.x,min.z) → (min.x,min.z)
    return {{mn.x, mx.y}, {mx.x, mx.y}, {mx.x, mn.y}, {mn.x, mn.y}};
}

namespace {

// FNV-1a 64 位：把每个数值的二进制逐字节混进哈希
struct Fnv {
    std::uint64_t h = 1469598103934665603ULL;
    void bytes(const void* p, size_t n) {
        const auto* b = static_cast<const unsigned char*>(p);
        for (size_t i = 0; i < n; ++i) {
            h ^= b[i];
            h *= 1099511628211ULL;
        }
    }
    template <class T>
    void add(const T& v) { bytes(&v, sizeof(T)); }
    void add(const glm::dvec2& v) { add(v.x); add(v.y); }
    void add(const glm::vec3& v) { add(v.x); add(v.y); add(v.z); }
    void poly(const std::vector<glm::dvec2>& p) {
        add(p.size());
        for (const auto& v : p) add(v);
    }
};

}  // namespace

std::uint64_t CityLayout::hash() const {
    Fnv f;
    f.add(seed);
    for (const auto& p : points) {
        f.add(static_cast<int>(p.kind));
        f.add(p.pos);
        f.add(p.gi);
        f.add(p.gj);
        for (int r : p.roads) f.add(r);
    }
    for (const auto& r : roads) {
        f.add(r.a);
        f.add(r.b);
        f.add(r.from);
        f.add(r.to);
        f.add(r.width);
        f.add(static_cast<int>(r.cls));
    }
    for (const auto& a : areas) {
        f.add(static_cast<int>(a.kind));
        f.add(static_cast<int>(a.cls));
        f.poly(a.poly);
    }
    for (const auto& v : volumes) {
        f.poly(v.footprint);
        f.add(v.height);
        f.add(v.color);
        f.add(v.block);
    }
    return f.h;
}

CityLayout generateCity(const CityParams& P, std::uint64_t seed) {
    CityLayout L;
    L.seed = seed;
    L.params = P;
    core::Pcg32 rng(seed);

    // ---- 1. 道路线的坐标：按路宽依次累加（还没平移） ----
    std::array<double, kLines> w{}, c{};
    for (int i = 0; i < kLines; ++i) w[i] = lineWidth(P, i);
    c[0] = w[0] * 0.5;
    for (int i = 1; i < kLines; ++i) c[i] = c[i - 1] + w[i - 1] * 0.5 + P.blockM + w[i] * 0.5;
    const double total = c[kLines - 1] + w[kLines - 1] * 0.5;

    // ---- 2. 出生点：中间竖向大路（线 3）的右侧车道中心，横线 3 和 4 之间；车头朝 -Z，右手是 +X ----
    // 双向两车道：中线两侧各一条车道，右侧车道中心离中线 1/4 路宽。整座城平移到让出生点落在原点
    const int mid = kLines / 2;
    const glm::dvec2 spawnLocal(c[mid] + w[mid] * 0.25, (c[mid] + c[mid + 1]) * 0.5);
    const glm::dvec2 off = -spawnLocal;
    for (int i = 0; i < kLines; ++i) {
        L.lineX[i] = c[i] + off.x;
        L.lineZ[i] = c[i] + off.y;
    }
    L.mapMin = off;
    L.mapMax = glm::dvec2(total) + off;
    L.spawn = glm::dvec2(0.0);
    L.spawnHeading = 0.0;

    // ---- 3. 点：7 × 7 个路口 ----
    auto pointIndex = [](int gi, int gj) { return gi + gj * kLines; };
    for (int gj = 0; gj < kLines; ++gj)
        for (int gi = 0; gi < kLines; ++gi) {
            CityPoint p;
            p.kind = CityPoint::Kind::Intersection;
            p.pos = {L.lineX[gi], L.lineZ[gj]};
            p.gi = gi;
            p.gj = gj;
            L.points.push_back(p);
        }

    // ---- 4. 线：相邻路口之间各一段路。横线 gj 上的路段沿 x，竖线 gi 上的路段沿 z ----
    auto addRoad = [&](int from, int to, int line, bool vertical) {
        CityRoad r;
        r.from = from;
        r.to = to;
        r.a = L.points[from].pos;
        r.b = L.points[to].pos;
        r.width = w[line];
        r.cls = lineClass(line);
        r.vertical = vertical;
        const int id = static_cast<int>(L.roads.size());
        L.roads.push_back(r);
        L.points[from].roads.push_back(id);
        L.points[to].roads.push_back(id);
    };
    for (int gj = 0; gj < kLines; ++gj)
        for (int gi = 0; gi + 1 < kLines; ++gi) addRoad(pointIndex(gi, gj), pointIndex(gi + 1, gj), gj, false);
    for (int gi = 0; gi < kLines; ++gi)
        for (int gj = 0; gj + 1 < kLines; ++gj) addRoad(pointIndex(gi, gj), pointIndex(gi, gj + 1), gi, true);

    CityPoint spawn;
    spawn.kind = CityPoint::Kind::Spawn;
    spawn.pos = L.spawn;
    L.points.push_back(spawn);

    // ---- 5. 面：路口方块 + 路段（两者拼起来正好铺满路面，互不重叠，避免深度冲突） ----
    for (const auto& p : L.points) {
        if (p.kind != CityPoint::Kind::Intersection) continue;
        const glm::dvec2 half(w[p.gi] * 0.5, w[p.gj] * 0.5);
        CityArea a;
        a.kind = CityArea::Kind::Junction;
        a.poly = rectPoly(p.pos - half, p.pos + half);
        a.cls = (lineClass(p.gi) == RoadClass::Major || lineClass(p.gj) == RoadClass::Major) ? RoadClass::Major : RoadClass::Minor;
        L.areas.push_back(a);
    }
    for (const auto& r : L.roads) {
        const CityPoint& pa = L.points[r.from];
        const CityPoint& pb = L.points[r.to];
        CityArea a;
        a.kind = CityArea::Kind::RoadSegment;
        a.cls = r.cls;
        const double hw = r.width * 0.5;
        if (r.vertical)  // 沿 z：两端各让出横线的半个路宽（那是路口方块）
            a.poly = rectPoly({r.a.x - hw, r.a.y + w[pa.gj] * 0.5}, {r.a.x + hw, r.b.y - w[pb.gj] * 0.5});
        else
            a.poly = rectPoly({r.a.x + w[pa.gi] * 0.5, r.a.y - hw}, {r.b.x - w[pb.gi] * 0.5, r.a.y + hw});
        L.areas.push_back(a);
    }

    // ---- 6. 街区：人行道一圈 → 内部地面 → 随机切地块 → 每块缩进后放楼 ----
    const double sw = P.sidewalkM;
    for (int bj = 0; bj < kBlocks; ++bj)
        for (int bi = 0; bi < kBlocks; ++bi) {
            const glm::dvec2 bmin(L.lineX[bi] + w[bi] * 0.5, L.lineZ[bj] + w[bj] * 0.5);
            const glm::dvec2 bmax(L.lineX[bi + 1] - w[bi + 1] * 0.5, L.lineZ[bj + 1] - w[bj + 1] * 0.5);
            const glm::dvec2 imin = bmin + sw, imax = bmax - sw;

            // 人行道：上下两条占满街区宽度，左右两条夹在中间（四条拼成一个回字，不重叠）
            auto addArea = [&](CityArea::Kind k, const glm::dvec2& mn, const glm::dvec2& mx) {
                CityArea a;
                a.kind = k;
                a.poly = rectPoly(mn, mx);
                L.areas.push_back(a);
            };
            addArea(CityArea::Kind::Sidewalk, bmin, {bmax.x, imin.y});
            addArea(CityArea::Kind::Sidewalk, {bmin.x, imax.y}, bmax);
            addArea(CityArea::Kind::Sidewalk, {bmin.x, imin.y}, {imin.x, imax.y});
            addArea(CityArea::Kind::Sidewalk, {imax.x, imin.y}, {bmax.x, imax.y});
            addArea(CityArea::Kind::BlockGround, imin, imax);

            // 地块：x、z 方向各切成 2–3 份，切口在均分位置附近随机抖动 ±15%（份宽），不会切出太窄的块
            auto cuts = [&](double lo, double hi) {
                const int n = rng.intRange(2, 3);
                std::vector<double> v{lo};
                for (int k = 1; k < n; ++k) v.push_back(lo + (hi - lo) * (k + rng.range(-0.15, 0.15)) / n);
                v.push_back(hi);
                return v;
            };
            const auto xs = cuts(imin.x, imax.x);
            const auto zs = cuts(imin.y, imax.y);
            for (size_t j = 0; j + 1 < zs.size(); ++j)
                for (size_t i = 0; i + 1 < xs.size(); ++i) {
                    const glm::dvec2 lmin(xs[i], zs[j]), lmax(xs[i + 1], zs[j + 1]);
                    if (rng.chance(P.emptyLot)) {
                        addArea(CityArea::Kind::LotEmpty, lmin, lmax);
                        continue;
                    }
                    addArea(CityArea::Kind::Lot, lmin, lmax);
                    // 楼房：四边各自随机缩进，所以楼和楼之间的缝宽窄不一，看起来不那么整齐
                    // 注意：每次取随机数单独写一句。C++ 不规定函数实参的求值顺序，
                    // 写成 dvec2(rng.range(), rng.range()) 换个编译器就可能先算第二个，城市就变了
                    double s[4];
                    for (double& sk : s) sk = rng.range(P.setbackMin, P.setbackMax);
                    // 转角留空（D045）：街区四个角上的地块，临街的两边再多退 cornerClear，
                    // 路口四周空出一块，骑车拐弯时有地方走大半径（F010）。s[0..3] 依次是 −x、−z、+x、+z 边
                    const bool west = i == 0, east = i + 2 == xs.size(), north = j == 0, south = j + 2 == zs.size();
                    if ((west || east) && (north || south)) {
                        s[west ? 0 : 2] += P.cornerClear;
                        s[north ? 1 : 3] += P.cornerClear;
                    }
                    const glm::dvec2 fmin = lmin + glm::dvec2(s[0], s[1]);
                    const glm::dvec2 fmax = lmax - glm::dvec2(s[2], s[3]);
                    CityVolume v;
                    v.footprint = rectPoly(fmin, fmax);
                    // 高度：u^1.5 让矮楼多、高楼少，天际线有起伏
                    v.height = P.heightMin + (P.heightMax - P.heightMin) * std::pow(rng.uniform(), 1.5);
                    const glm::vec3 base = P.palette[rng.below(static_cast<std::uint32_t>(P.palette.size()))];
                    v.color = glm::min(base * static_cast<float>(rng.range(0.85, 1.08)), glm::vec3(1.0f));
                    v.block = bi + bj * kBlocks;
                    L.volumes.push_back(v);
                }
        }
    return L;
}

}  // namespace ride
