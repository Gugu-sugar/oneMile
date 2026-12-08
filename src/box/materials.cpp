#include "box/materials.h"

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

namespace box::materials {

namespace {

// 整数哈希（无状态）：同样的 (x, y, seed) 永远给同样的结果，所以格点上的随机数不依赖生成顺序
uint32_t hash3(uint32_t x, uint32_t y, uint32_t seed) {
    uint32_t h = seed * 0x9E3779B9u;
    h ^= x * 0x85EBCA6Bu;
    h = (h << 13) | (h >> 19);
    h ^= y * 0xC2B2AE35u;
    h ^= h >> 16;
    h *= 0x7FEB352Du;
    h ^= h >> 15;
    h *= 0x846CA68Bu;
    h ^= h >> 16;
    return h;
}
float hashUnit(uint32_t x, uint32_t y, uint32_t seed) { return static_cast<float>(hash3(x, y, seed) >> 8) * (1.0f / 16777216.0f); }

int wrap(int i, int p) {
    const int m = i % p;
    return m < 0 ? m + p : m;
}
float smooth(float t) { return t * t * (3.0f - 2.0f * t); }
uint8_t toByte(float v) { return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0f, 1.0f) * 255.0f)); }

gfx::Image makeImage(int size, int channels) {
    gfx::Image img;
    img.width = img.height = size;
    img.channels = channels;
    img.data.assign(static_cast<size_t>(size) * size * channels, 0);
    return img;
}

// 周期 Voronoi：cells × cells 个格，每格一个随机特征点。返回最近点的编号、F1（最近距离）、F2（次近距离），
// 以及从最近特征点指向 p 的向量 d1、次近特征点的编号。坐标单位是「格」。
struct Voronoi {
    uint32_t id1 = 0, id2 = 0;
    float f1 = 1e9f, f2 = 1e9f;
    glm::vec2 d1{0.0f}, d2{0.0f};
};
Voronoi voronoi(glm::vec2 p, int cells, uint32_t seed) {
    Voronoi r;
    const int cx = static_cast<int>(std::floor(p.x)), cy = static_cast<int>(std::floor(p.y));
    for (int oy = -1; oy <= 1; ++oy)
        for (int ox = -1; ox <= 1; ++ox) {
            const int gx = cx + ox, gy = cy + oy;
            const uint32_t wx = static_cast<uint32_t>(wrap(gx, cells)), wy = static_cast<uint32_t>(wrap(gy, cells));
            // 特征点在格子里的位置由「取模后的格号」决定 → 周期
            const glm::vec2 site(gx + hashUnit(wx, wy, seed), gy + hashUnit(wx, wy, seed + 101u));
            const glm::vec2 d = p - site;
            const float dist = glm::length(d);
            const uint32_t id = wy * static_cast<uint32_t>(cells) + wx;
            if (dist < r.f1) {
                r.f2 = r.f1; r.id2 = r.id1; r.d2 = r.d1;
                r.f1 = dist; r.id1 = id; r.d1 = d;
            } else if (dist < r.f2) {
                r.f2 = dist; r.id2 = id; r.d2 = d;
            }
        }
    return r;
}

}  // namespace

float valueNoise(float x, float y, int px, int py, uint32_t seed) {
    const int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    const float fx = smooth(x - static_cast<float>(ix)), fy = smooth(y - static_cast<float>(iy));
    auto at = [&](int gx, int gy) {
        return hashUnit(static_cast<uint32_t>(wrap(gx, px)), static_cast<uint32_t>(wrap(gy, py)), seed);
    };
    const float a = at(ix, iy), b = at(ix + 1, iy), c = at(ix, iy + 1), d = at(ix + 1, iy + 1);
    return (a + (b - a) * fx) + ((c + (d - c) * fx) - (a + (b - a) * fx)) * fy;
}

float fbm(float x, float y, int px, int py, int octaves, uint32_t seed) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int k = 0; k < octaves; ++k) {
        sum += amp * valueNoise(x, y, px, py, seed + 977u * static_cast<uint32_t>(k));
        norm += amp;
        x *= 2.0f; y *= 2.0f; px *= 2; py *= 2;
        amp *= 0.5f;
    }
    return sum / norm;
}

// 皱铝箔的高度场。揉皱的铝箔 = 很多块各自倾斜的小平面，相邻平面在折痕处相交。
// 做法（四层，大折痕 → 小折痕，叠在一起）：
//   ① Voronoi 把平面分成很多格，每格是一块平面：h = g·d，g 是这一格随机的倾斜（坡度），d 是点到格子特征点的向量；
//   ② 两格交界处高度不连续 → 在交界附近（F2 − F1 小）把两块平面的高度平均过去，表面连续，交界就成了一道折痕；
//   ③ 交界线上再压一道很浅的凹槽（折痕本身）。
// 只用一层时所有格子一样大，看起来像蜂窝或碎玻璃；四种大小的格子叠起来，大折痕上套着小折痕，才像揉过的铝箔。
std::vector<float> foilHeight(int size, uint32_t seed) {
    std::vector<float> h(static_cast<size_t>(size) * size, 0.0f);
    struct Layer { int cells; float amp; float crease; };
    const Layer layers[] = {{4, 1.0f, 0.06f}, {9, 0.75f, 0.05f}, {19, 0.5f, 0.04f}, {41, 0.3f, 0.03f}};
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const glm::vec2 uv((static_cast<float>(x) + 0.5f) / static_cast<float>(size),
                               (static_cast<float>(y) + 0.5f) / static_cast<float>(size));
            float sum = 0.0f;
            uint32_t ls = seed;
            for (const Layer& L : layers) {
                ls = ls * 31u + 7u;
                const Voronoi v = voronoi(uv * static_cast<float>(L.cells), L.cells, ls);
                auto slope = [&](uint32_t id) {
                    const float a = 6.2831853f * hashUnit(id, 17u, ls), m = 0.1f + 0.5f * hashUnit(id, 29u, ls);
                    return m * glm::vec2(std::cos(a), std::sin(a));
                };
                const float h1 = glm::dot(slope(v.id1), v.d1), h2 = glm::dot(slope(v.id2), v.d2);
                const float gap = v.f2 - v.f1;  // 到交界线的距离（的两倍左右），单位：格
                const float t = smooth(std::clamp(gap / 0.12f, 0.0f, 1.0f));
                const float facet = h1 + (0.5f * (h1 + h2) - h1) * (1.0f - t);
                const float groove = std::exp(-gap / 0.03f);  // 折痕的凹槽
                sum += L.amp * (facet - L.crease * groove) / static_cast<float>(L.cells);
            }
            h[static_cast<size_t>(y) * size + x] = sum;
        }
    return h;
}

gfx::Image heightToNormal(const std::vector<float>& h, int size, float strength) {
    gfx::Image img = makeImage(size, 3);
    const float inv2du = 0.5f * static_cast<float>(size);  // 相邻两格的 u 相差 1/size，中心差分跨两格
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            auto at = [&](int xx, int yy) { return h[static_cast<size_t>(wrap(yy, size)) * size + wrap(xx, size)]; };
            const float dhdu = (at(x + 1, y) - at(x - 1, y)) * inv2du;
            const float dhdv = (at(x, y + 1) - at(x, y - 1)) * inv2du;
            const glm::vec3 n = glm::normalize(glm::vec3(-strength * dhdu, -strength * dhdv, 1.0f));
            uint8_t* p = &img.data[(static_cast<size_t>(y) * size + x) * 3];
            p[0] = toByte(n.x * 0.5f + 0.5f);
            p[1] = toByte(n.y * 0.5f + 0.5f);
            p[2] = toByte(n.z * 0.5f + 0.5f);
        }
    return img;
}

MaterialImages makeFoil(int size, uint32_t seed) {
    MaterialImages m;
    const std::vector<float> h = foilHeight(size, seed);
    m.normal = heightToNormal(h, size, 1.0f);
    // 粗糙度：平整处 0.2 左右，折痕（法线变化剧烈、微观上更皱）处更粗糙
    m.roughness = makeImage(size, 1);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const uint8_t* n = &m.normal.data[(static_cast<size_t>(y) * size + x) * 3];
            const float tilt = 1.0f - (static_cast<float>(n[2]) / 255.0f * 2.0f - 1.0f);  // 0 = 朝正上
            const float u = static_cast<float>(x) / static_cast<float>(size), v = static_cast<float>(y) / static_cast<float>(size);
            const float speck = fbm(u * 64.0f, v * 64.0f, 64, 64, 2, seed + 5u);
            m.roughness.data[static_cast<size_t>(y) * size + x] = toByte(0.18f + 0.9f * tilt + 0.12f * speck);
        }
    return m;
}

MaterialImages makePorcelain(int size, uint32_t seed) {
    MaterialImages m;
    std::vector<float> h(static_cast<size_t>(size) * size);
    m.albedo = makeImage(size, 3);
    m.roughness = makeImage(size, 1);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(size), v = static_cast<float>(y) / static_cast<float>(size);
            const size_t i = static_cast<size_t>(y) * size + x;
            h[i] = 0.004f * fbm(u * 12.0f, v * 12.0f, 12, 12, 3, seed);  // 釉面的「橘皮」：很缓、很浅
            const float tone = 0.97f + 0.03f * fbm(u * 6.0f, v * 6.0f, 6, 6, 2, seed + 3u);
            uint8_t* a = &m.albedo.data[i * 3];
            a[0] = toByte(tone);
            a[1] = toByte(tone * 0.995f);
            a[2] = toByte(tone * 0.985f);
            m.roughness.data[i] = toByte(0.07f + 0.05f * fbm(u * 24.0f, v * 24.0f, 24, 24, 2, seed + 9u));
        }
    m.normal = heightToNormal(h, size, 1.0f);
    return m;
}

MaterialImages makePaper(int size, uint32_t seed) {
    MaterialImages m;
    std::vector<float> h(static_cast<size_t>(size) * size);
    m.albedo = makeImage(size, 3);
    m.roughness = makeImage(size, 1);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(size), v = static_cast<float>(y) / static_cast<float>(size);
            const size_t i = static_cast<size_t>(y) * size + x;
            // 纤维：u 方向的格数是 v 方向的 8 倍 → 每个噪声斑沿 v 拉长成细丝
            const float fiber = fbm(u * 96.0f, v * 12.0f, 96, 12, 3, seed);
            const float cloud = fbm(u * 8.0f, v * 8.0f, 8, 8, 3, seed + 1u);  // 纸浆不匀的大片明暗
            h[i] = 0.0008f * fiber + 0.0015f * cloud;
            const float tone = 0.90f + 0.06f * cloud + 0.05f * (fiber - 0.5f);
            uint8_t* a = &m.albedo.data[i * 3];
            a[0] = toByte(tone);
            a[1] = toByte(tone * 0.99f);
            a[2] = toByte(tone * 0.96f);
            m.roughness.data[i] = toByte(0.78f + 0.12f * fiber);
        }
    m.normal = heightToNormal(h, size, 1.0f);
    return m;
}

MaterialImages makeFries(int size, uint32_t seed) {
    MaterialImages m;
    std::vector<float> h(static_cast<size_t>(size) * size);
    m.albedo = makeImage(size, 3);
    m.roughness = makeImage(size, 1);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(size), v = static_cast<float>(y) / static_cast<float>(size);
            const size_t i = static_cast<size_t>(y) * size + x;
            const float ridge = fbm(u * 24.0f, v * 3.0f, 24, 3, 3, seed);        // 沿 v（薯条长度方向）的竖纹
            const float pit = fbm(u * 20.0f, v * 20.0f, 20, 20, 2, seed + 2u);   // 小坑
            const float pitMask = std::clamp((pit - 0.62f) / 0.12f, 0.0f, 1.0f);
            h[i] = 0.004f * ridge - 0.003f * pitMask;
            // 颜色倍数：坑里和竖纹的凹处炸得更深（偏褐）
            const float shade = 1.0f - 0.18f * pitMask - 0.10f * (0.5f - ridge);
            uint8_t* a = &m.albedo.data[i * 3];
            a[0] = toByte(shade);
            a[1] = toByte(shade * (1.0f - 0.10f * pitMask));
            a[2] = toByte(shade * (1.0f - 0.25f * pitMask));
            m.roughness.data[i] = toByte(0.42f + 0.25f * pit);  // 有油的地方更光
        }
    m.normal = heightToNormal(h, size, 1.0f);
    return m;
}

// ---- 保温袋铝膜（T023 第二版）----

void fft2d(std::vector<std::complex<double>>& a, int n, bool inverse) {
    constexpr double kPi = 3.14159265358979323846;
    // 旋转因子 e^(∓2πi·j/n) 先算好一张表，长度为 len 的那一级每隔 n/len 取一个
    std::vector<std::complex<double>> tw(static_cast<size_t>(n / 2));
    for (int j = 0; j < n / 2; ++j) tw[j] = std::polar(1.0, (inverse ? 2.0 : -2.0) * kPi * j / static_cast<double>(n));
    // 一维 Cooley–Tukey（迭代版）：先按位反转重排，再逐级做蝶形
    auto fft1 = [&](std::complex<double>* x) {
        for (int i = 1, j = 0; i < n; ++i) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(x[i], x[j]);
        }
        for (int len = 2; len <= n; len <<= 1) {
            const int step = n / len;
            for (int i = 0; i < n; i += len)
                for (int j = 0; j < len / 2; ++j) {
                    const std::complex<double> w = tw[static_cast<size_t>(j) * step];
                    const std::complex<double> u = x[i + j], v = x[i + j + len / 2] * w;
                    x[i + j] = u + v;
                    x[i + j + len / 2] = u - v;
                }
        }
    };
    // 二维 = 先对每一行做一维，再对每一列做一维
    for (int y = 0; y < n; ++y) fft1(&a[static_cast<size_t>(y) * n]);
    std::vector<std::complex<double>> col(n);
    for (int x = 0; x < n; ++x) {
        for (int y = 0; y < n; ++y) col[y] = a[static_cast<size_t>(y) * n + x];
        fft1(col.data());
        for (int y = 0; y < n; ++y) a[static_cast<size_t>(y) * n + x] = col[y];
    }
    if (inverse) {
        const double s = 1.0 / (static_cast<double>(n) * n);
        for (auto& c : a) c *= s;
    }
}

MaterialImages makeBagFoil(int size, uint32_t seed, const BagFoilParams& p) {
    constexpr double kPi = 3.14159265358979323846;
    const int n = size;
    const size_t nn = static_cast<size_t>(n) * n;
    // 频率用「每张贴图多少个周期」（整数格点 k）。物理频率 = k / texMm（周期/mm），所以
    // 周期 T mm ↔ k = texMm / T；相关长度 ℓ mm 的高斯 ↔ 频域标准差 texMm / (2πℓ)
    const double L = p.texMm;
    const double f0 = L / p.ribMm, sRib = p.ribBandwidth * f0;
    const double sLong = L / (2.0 * kPi * p.ribLongMm), sShort = L / (2.0 * kPi * p.ribShortMm);
    const double sSpeck = L / (2.0 * kPi * p.speckMm);
    const double sWaveY = L / (2.0 * kPi * p.waveMm), sWaveX = sWaveY / 3.0;  // 横向拉长 3 倍：一条条横着的鼓包
    auto g = [](double d, double s) { return std::exp(-0.5 * d * d / (s * s)); };
    auto kOf = [n](int i) { return i < n / 2 ? i : i - n; };

    // 三种成分的功率谱 P(kx, ky)
    auto power = [&](int c, double kx, double ky) -> double {
        switch (c) {
            case 0: {  // 竖肋：在 kx = ±f0 的两个瓣；纵向是长、短两种宽度的混合（各自归一化成单位面积，share 才是能量比例）
                const double across = g(std::fabs(kx) - f0, sRib);
                const double along = p.ribLongShare * g(ky, sLong) / sLong + (1.0 - p.ribLongShare) * g(ky, sShort) / sShort;
                return across * along;
            }
            case 1: return g(std::hypot(kx, ky), sSpeck);  // 麻点：各向同性
            default: return g(kx, sWaveX) * g(ky, sWaveY);  // 大褶皱：低频
        }
    };
    const float target[3] = {p.ribSlope, p.speckSlope, p.waveSlope};

    std::vector<double> gx(nn, 0.0), gy(nn, 0.0);
    std::vector<std::complex<double>> dx(nn), dy(nn);
    for (int c = 0; c < 3; ++c) {
        if (target[c] <= 0.0f) continue;
        for (int iy = 0; iy < n; ++iy)
            for (int ix = 0; ix < n; ++ix) {
                const size_t idx = static_cast<size_t>(iy) * n + ix;
                // 实数场要求 H(−k) = H(k)*（厄米对称）：一对 ±k 只掷一次相位，编号小的那个是「本尊」，另一个取共轭
                const int px = (n - ix) % n, py = (n - iy) % n;
                const size_t pidx = static_cast<size_t>(py) * n + px;
                if (idx == pidx) {  // 自己和自己共轭（直流、奈奎斯特）：不要
                    dx[idx] = dy[idx] = 0.0;
                    continue;
                }
                const bool self = idx < pidx;
                const int hx = self ? ix : px, hy = self ? iy : py;
                const double phase = 2.0 * kPi * hashUnit(static_cast<uint32_t>(hx), static_cast<uint32_t>(hy), seed + 101u * static_cast<uint32_t>(c));
                const double kx = kOf(ix), ky = kOf(iy);
                const std::complex<double> h = std::polar(std::sqrt(power(c, kx, ky)), self ? phase : -phase);
                // 坡度在频域里求：∂/∂u ↔ 乘 i·2π·kx（奈奎斯特那一列 / 行的导数不对称，置 0）
                const double mx = (ix == n / 2) ? 0.0 : 2.0 * kPi * kx, my = (iy == n / 2) ? 0.0 : 2.0 * kPi * ky;
                dx[idx] = std::complex<double>(0.0, mx) * h;
                dy[idx] = std::complex<double>(0.0, my) * h;
            }
        fft2d(dx, n, true);
        fft2d(dy, n, true);
        double ms = 0.0;
        for (size_t i = 0; i < nn; ++i) ms += dx[i].real() * dx[i].real() + dy[i].real() * dy[i].real();
        const double rms = std::sqrt(ms / static_cast<double>(nn));
        if (rms <= 0.0) continue;
        const double k = target[c] / rms;  // 缩放到目标 RMS 坡度（坡度无量纲，和贴图多大无关）
        for (size_t i = 0; i < nn; ++i) {
            gx[i] += k * dx[i].real();
            gy[i] += k * dy[i].real();
        }
    }

    MaterialImages m;
    m.normal = makeImage(n, 3);
    m.roughness = makeImage(n, 1);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const size_t i = static_cast<size_t>(y) * n + x;
            // 坡度 → 法线：n = normalize(−∂h/∂u, −∂h/∂v, 1)，和 heightToNormal 同一约定
            const glm::vec3 nv = glm::normalize(glm::vec3(static_cast<float>(-gx[i]), static_cast<float>(-gy[i]), 1.0f));
            uint8_t* q = &m.normal.data[i * 3];
            q[0] = toByte(nv.x * 0.5f + 0.5f);
            q[1] = toByte(nv.y * 0.5f + 0.5f);
            q[2] = toByte(nv.z * 0.5f + 0.5f);
            // 底子粗糙度带一点大尺度的起伏（参考图 1 里一片亮一片暗），±15%
            const float u = static_cast<float>(x) / static_cast<float>(n), v = static_cast<float>(y) / static_cast<float>(n);
            const float var = fbm(u * 6.0f, v * 6.0f, 6, 6, 3, seed + 7u);
            m.roughness.data[i] = toByte(p.roughness * (0.85f + 0.3f * var));
        }
    return m;
}

std::vector<gfx::Image> roughnessMips(const gfx::Image& normal, const gfx::Image& roughness, float normalStrength) {
    std::vector<gfx::Image> out;
    const int n = normal.width;
    if (!normal.valid() || !roughness.valid() || normal.height != n || roughness.width != n || roughness.height != n) return out;
    // 每个纹素的 5 个量：α²、sx、sy、sx²、sy²；往上一级就是 2×2 求平均。方差 = E[s²] − E[s]²
    std::vector<double> a2(static_cast<size_t>(n) * n), sx(a2.size()), sy(a2.size()), sx2(a2.size()), sy2(a2.size());
    for (size_t i = 0; i < a2.size(); ++i) {
        const uint8_t* q = &normal.data[i * 3];
        const double nx = (q[0] / 255.0 * 2.0 - 1.0) * normalStrength, ny = (q[1] / 255.0 * 2.0 - 1.0) * normalStrength;
        const double nz = std::max(0.05, q[2] / 255.0 * 2.0 - 1.0);
        sx[i] = nx / nz;  // 着色器里 xy 乘了强度再归一化，坡度 = (s·nx) / nz
        sy[i] = ny / nz;
        sx2[i] = sx[i] * sx[i];
        sy2[i] = sy[i] * sy[i];
        const double r = roughness.data[i] / 255.0;
        a2[i] = r * r * r * r;  // α = r²，α²= r⁴
    }
    for (int m = n / 2; m >= 1; m /= 2) {
        const int pm = m * 2;
        auto down = [&](std::vector<double>& v) {
            std::vector<double> o(static_cast<size_t>(m) * m);
            for (int y = 0; y < m; ++y)
                for (int x = 0; x < m; ++x) {
                    const size_t a = static_cast<size_t>(2 * y) * pm + 2 * x;
                    o[static_cast<size_t>(y) * m + x] = 0.25 * (v[a] + v[a + 1] + v[a + pm] + v[a + pm + 1]);
                }
            v.swap(o);
        };
        down(a2), down(sx), down(sy), down(sx2), down(sy2);
        gfx::Image img = makeImage(m, 1);
        for (size_t i = 0; i < a2.size(); ++i) {
            const double var = std::max(0.0, sx2[i] - sx[i] * sx[i]) + std::max(0.0, sy2[i] - sy[i] * sy[i]);
            img.data[i] = toByte(static_cast<float>(std::pow(a2[i] + var, 0.25)));
        }
        out.push_back(std::move(img));
    }
    return out;
}

}  // namespace box::materials
