#include "box/splash.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace box {
namespace {
using Cell = std::array<int, 3>;
struct CellHash {
    size_t operator()(const Cell& c) const {
        return static_cast<size_t>(static_cast<uint32_t>(c[0]) * 73856093u ^
                                   static_cast<uint32_t>(c[1]) * 19349663u ^
                                   static_cast<uint32_t>(c[2]) * 83492791u);
    }
};
}

void Splash::relaxVelocities(std::vector<SplashParticle>& parts, const SplashParams& p, double dt) {
    const double h = p.neighborRadius;
    if (h <= 0.0 || dt <= 0.0 || parts.size() < 2) return;
    std::unordered_map<Cell, std::vector<size_t>, CellHash> bins;
    const auto cell = [h](const glm::dvec3& x) {
        return Cell{static_cast<int>(std::floor(x.x / h)), static_cast<int>(std::floor(x.y / h)),
                    static_cast<int>(std::floor(x.z / h))};
    };
    for (size_t i = 0; i < parts.size(); ++i)
        if (parts[i].generation == 0 && parts[i].volume > 0.0) bins[cell(parts[i].pos)].push_back(i);
    struct Pair { size_t i, j; glm::dvec3 dir; double distance, weight; };
    std::vector<Pair> pairs;
    pairs.reserve(parts.size() * 24);
    std::vector<int> count(parts.size(), 0);
    // 只做键查找，不遍历哈希表；邻居和粒子顺序固定，平台相同的回放逐位可复现。
    for (size_t i = 0; i < parts.size(); ++i) {
        if (parts[i].generation != 0 || parts[i].volume <= 0.0) continue;
        const Cell c = cell(parts[i].pos);
        for (int z = -1; z <= 1; ++z) for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
            const auto it = bins.find(Cell{c[0] + x, c[1] + y, c[2] + z});
            if (it == bins.end()) continue;
            for (size_t j : it->second) {
                if (j <= i) continue;
                const glm::dvec3 d = parts[j].pos - parts[i].pos;
                const double r = glm::length(d);
                if (r >= h) continue;
                // 重合点也给确定的分离方向；不能留下除零或永远粘住的点。
                const glm::dvec3 n = r > 1e-12 ? d / r : glm::dvec3(1.0, 0.0, 0.0);
                pairs.push_back({i, j, n, r, (1.0 - r / h) * (1.0 - r / h)});
                ++count[i]; ++count[j];
            }
        }
    }
    std::vector<glm::dvec3> dv(parts.size(), glm::dvec3(0.0));
    const double smooth = 1.0 - std::exp(-std::max(p.xsphRate, 0.0) * dt);
    for (const Pair& pair : pairs) {
        const auto& a = parts[pair.i]; const auto& b = parts[pair.j];
        // V^(1/3) 是采样尺度，不是渲染球的直径。内聚与排斥只做弱修正，不宣称不可压缩。
        const double spacing = 0.5 * (std::cbrt(a.volume) + std::cbrt(b.volume));
        const double rest = std::min(spacing, 0.6 * h);
        const double repel = std::max(0.0, 1.0 - pair.distance / std::max(rest, 1e-9));
        const double attract = pair.distance > rest ? p.cohesion * pair.weight : 0.0;
        const double denom = static_cast<double>(std::max(count[pair.i], count[pair.j]));
        const glm::dvec3 delta = pair.dir * (dt * (attract - p.repulsion * repel)) +
                                (b.vel - a.vel) * (smooth * pair.weight / denom);
        // 成对、质量加权交换：Va*dva + Vb*dvb = 0，即使体积不同也守恒动量。
        dv[pair.i] += delta * (b.volume / (a.volume + b.volume));
        dv[pair.j] -= delta * (a.volume / (a.volume + b.volume));
    }
    double peak = 0.0;
    for (const auto& d : dv) peak = std::max(peak, glm::length(d));
    const double cap = std::max(0.0, p.maxNeighborDv) * dt * 120.0;
    const double scale = peak > cap && peak > 0.0 ? cap / peak : 1.0;
    // 全体共用缩放因子：逐粒子截断会破坏成对动量守恒。
    for (size_t i = 0; i < parts.size(); ++i) parts[i].vel += scale * dv[i];
}
}  // namespace box
