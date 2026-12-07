#include "box/splash.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace box {
namespace {
// 三维格子坐标压成一个 64 位键：x 在最低位，所以同一 (y, z) 行里 x 相邻的格子在排序后也相邻，
// 查一个点周围 3×3×3 格只要 9 次二分查找（每次取 x-1..x+1 一段连续区间）。
// 每维 21 位、加偏移 2^20：箱子半宽 0.2 m，格子最小 3 mm，坐标绝对值不到 100，远小于 2^20。
constexpr int64_t kBias = int64_t(1) << 20;
uint64_t cellKey(int64_t x, int64_t y, int64_t z) {
    return (static_cast<uint64_t>(z + kBias) << 42) | (static_cast<uint64_t>(y + kBias) << 21) |
           static_cast<uint64_t>(x + kBias);
}
}  // namespace

// 弱邻域作用（D087）：只对从碗沿出的主体粒子（第 0 代）做，溅起的小液滴保持纯抛体。
// 每一对邻居（距离 < h）交换一点速度：
//   太近（< 静止间距）→ 推开；静止间距到 h 之间 → 弱吸引（内聚）；再加 XSPH 式的速度平滑（往两者平均速度靠）。
// 这一对的修正 d 按体积分给两点：dva = Vb/(Va+Vb)·d，dvb = −Va/(Va+Vb)·d，所以 Va·dva + Vb·dvb = 0，动量守恒。
// 限速是逐对的：每对的 |d| 不超过 上限 / max(两点的邻居数)，于是每个点所有修正加起来也不超过上限，
// 而且每一对仍然守恒；一个挤得太近的点不会把全体的修正一起压小（旧版是全体共用一个缩放因子）。
void Splash::relaxVelocities(std::vector<SplashParticle>& parts, const SplashParams& p, double dt) {
    const double h = p.neighborRadius;
    if (h <= 0.0 || dt <= 0.0 || parts.size() < 2) return;
    // 排序表里直接存位置：扫邻居时顺序读这张表，不去随机读整个粒子结构（那样缓存命中很差，是旧版慢的主因）
    struct Entry { uint64_t key; uint32_t index; int64_t cx, cy, cz; glm::dvec3 pos; };
    std::vector<Entry> cells;
    cells.reserve(parts.size());
    for (size_t i = 0; i < parts.size(); ++i) {
        if (parts[i].generation != 0 || parts[i].volume <= 0.0) continue;
        const glm::dvec3& x = parts[i].pos;
        const int64_t cx = static_cast<int64_t>(std::floor(x.x / h)), cy = static_cast<int64_t>(std::floor(x.y / h)),
                      cz = static_cast<int64_t>(std::floor(x.z / h));
        cells.push_back({cellKey(cx, cy, cz), static_cast<uint32_t>(i), cx, cy, cz, x});
    }
    if (cells.size() < 2) return;
    // 键相同按下标排：顺序只取决于粒子数组，回放逐位可复现
    std::sort(cells.begin(), cells.end(),
              [](const Entry& a, const Entry& b) { return a.key != b.key ? a.key < b.key : a.index < b.index; });

    // 每一对只收一次：只找排序表里排在自己后面的点。键按 z、y、x 排，所以 (z, y) 偏移在 (0, 0) 之前的那几行
    // 整行都排在自己前面，直接跳过；(0, 0) 这一行从自己的下一个开始；之后的行整段都要
    struct Pair { uint32_t i, j; glm::dvec3 dir; double distance, weight; };
    std::vector<Pair> pairs;
    pairs.reserve(cells.size() * 16);
    std::vector<int> count(parts.size(), 0);
    const double h2 = h * h;
    const auto keyLess = [](const Entry& a, uint64_t k) { return a.key < k; };
    for (size_t a = 0; a < cells.size(); ++a) {
        const Entry& e = cells[a];
        for (int z = 0; z <= 1; ++z) for (int y = -1; y <= 1; ++y) {
            if (z == 0 && y < 0) continue;
            const uint64_t lo = cellKey(e.cx - 1, e.cy + y, e.cz + z), hi = cellKey(e.cx + 1, e.cy + y, e.cz + z);
            auto it = (z == 0 && y == 0) ? cells.begin() + static_cast<std::ptrdiff_t>(a + 1)
                                         : std::lower_bound(cells.begin(), cells.end(), lo, keyLess);
            for (; it != cells.end() && it->key <= hi; ++it) {
                const glm::dvec3 d = it->pos - e.pos;
                const double r2 = glm::dot(d, d);
                if (r2 >= h2) continue;
                const double r = std::sqrt(r2);
                // 重合点也给确定的分离方向；不能留下除零或永远粘住的点。
                const glm::dvec3 n = r > 1e-12 ? d / r : glm::dvec3(1.0, 0.0, 0.0);
                pairs.push_back({e.index, it->index, n, r, (1.0 - r / h) * (1.0 - r / h)});
                ++count[e.index]; ++count[it->index];
            }
        }
    }
    // 收集顺序 = 排好序的格子顺序，完全由粒子的位置和下标决定，所以累加顺序也是确定的

    std::vector<glm::dvec3> dv(parts.size(), glm::dvec3(0.0));
    const double smooth = 1.0 - std::exp(-std::max(p.xsphRate, 0.0) * dt);
    const double cap = std::max(0.0, p.maxNeighborDv) * dt * 120.0;  // 上限按 120 Hz 定义，换步长时等比
    // V^(1/3) 是采样尺度，不是渲染球的直径。每个点只算一次（立方根很贵：每对都算时它占了这一步的大半时间）
    std::vector<double> size(parts.size(), 0.0);
    for (const Entry& e : cells) size[e.index] = std::cbrt(parts[e.index].volume);
    for (const Pair& pair : pairs) {
        const auto& a = parts[pair.i]; const auto& b = parts[pair.j];
        // 内聚与排斥只做弱修正，不宣称不可压缩。
        const double spacing = 0.5 * (size[pair.i] + size[pair.j]);
        const double rest = std::min(spacing, 0.6 * h);
        const double repel = std::max(0.0, 1.0 - pair.distance / std::max(rest, 1e-9));
        const double attract = pair.distance > rest ? p.cohesion * pair.weight : 0.0;
        const double denom = static_cast<double>(std::max(count[pair.i], count[pair.j]));
        glm::dvec3 delta = pair.dir * (dt * (attract - p.repulsion * repel)) +
                           (b.vel - a.vel) * (smooth * pair.weight / denom);
        const double len = glm::length(delta), pairCap = cap / denom;
        if (len > pairCap) delta *= pairCap / len;
        dv[pair.i] += delta * (b.volume / (a.volume + b.volume));
        dv[pair.j] -= delta * (a.volume / (a.volume + b.volume));
    }
    for (size_t i = 0; i < parts.size(); ++i) parts[i].vel += dv[i];
}
}  // namespace box
