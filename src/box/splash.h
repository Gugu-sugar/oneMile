#pragma once
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "box/containers.h"
#include "box/soup_swe.h"
#include "box/stain.h"

namespace box {

// 飞溅粒子（T022，tech-spec §4.3b）：汤从碗沿洒出去时的液团和溅起的液滴。这个文件没有 GL 调用，可以单元测试。
// 算法说明见 docs/algorithms/splash.md。
//
// 两级（D085）：汤翻过碗沿时是一片液膜，要靠表面张力慢慢掐断才会碎成小珠（Rayleigh–Plateau 不稳定），
// 而碗沿到箱底只落 0.1 s 左右，来不及碎完。所以空中是大小不一的液团；砸到箱底那一下才溅出细碎的小液滴。
//
// 粒子系统的三件事：
//   生成：浅水方程（T006）每步给出「从哪段碗沿、往哪、多快、流出多少汤」（溢出事件）；碗沿分成 32 个扇区，
//         每个扇区攒够一团的汤（每团大小随机）才出一团（这段碗沿停了就把零头一次放完）；
//   更新：每团在箱子坐标系里受等效重力 g_eff 做抛体运动（箱子跟着车加减速、转弯，这个坐标系不是惯性系，
//         但惯性力已经包含在 g_eff 里了，和汤、薯条一样）；撞上箱壁、碗外壁、纸盒时处理碰撞；
//   死亡：落到箱底 → 摊开成一块湿痕（D084），砸得够快时按体积溅起一圈小液滴；落进纸盒 → 直接消失
//         （T024：落进薯条桶、落到盖子或盘子上也一样）。
//
// 体积账本（每一项只增不减，任何时刻都满足）：
//   洒出的总体积 = 还在扇区里攒着的 + 空中的 + 落到箱底的 + 落进纸盒的 + 粒子满了退回 T008 解析落点的

struct SplashParams {
    // ---- A+（D087）：连续出流 + 有界、质量加权的邻域作用，场景显式开启 ----
    bool continuous = false;
    double particleVolume = 0.027e-6;  // 每个采样点最多多大 m³（0.027 mL，约 3 mm 间距）
    double sourceWidth = 0.0027;       // 一条溢出事件对应的碗沿弧长 m（场景里取浅水网格的格宽）
    double sourceUp = 0.045;           // 采样点越过碗沿时向上的初速 m/s
    double sourceJitter = 0.05;        // 采样点出射速度的随机扰动（相对流速）：径向 ±它、切向 ±它，向上 ±它（相对 sourceUp）
    double neighborRadius = 0.006;     // 邻域半径 m（也是排序用的格子边长）
    double cohesion = 1.0;             // 内聚加速度尺度 m/s²
    double repulsion = 12.0;           // 短程排斥加速度尺度 m/s²
    double xsphRate = 8.0;             // 平滑率 s⁻¹
    double maxNeighborDv = 0.06;       // 每个点每 1/120 s 的邻域修正总和上限 m/s（逐对限制，见 relaxVelocities）
    double crownSpread = 1.4;          // A+ 溅起时往四周散开的水平速度 = 弹起速度 × 它（旧模式写死 0.5）
    double crownUp = 0.45;             // A+ 溅起时的竖直速度 = 弹起速度 × 它（旧模式写死 1.0）
    // ---- 液团（D085）----
    double blobMin = 0.3e-6;       // 液团体积的下限 m³（0.3 mL，等效半径约 4.2 mm）
    double blobMax = 2.0e-6;       // 上限 m³（2 mL，约 7.8 mm）。每团在两者之间按对数均匀随机：小团多、大团少
    int maxPerEvent = 12;          // 一个扇区一步最多出几团：洒得猛时最后一团把额度全带走
    int maxParticles = 800;        // 同时最多多少颗（液团 + 溅起的液滴）；满了以后新洒的汤退回 T008 的解析落点
    double jitter = 0.25;          // 出射速度的随机扰动（相对流速的比例）：大小 ±jitter，切向 ±jitter/2
    double upSpeed = 0.15;         // 向上的初速 m/s（每团在 0.5–1 倍之间随机）：汤越过碗沿时有一点向上的弧
    double posJitter = 0.008;      // 出发点沿碗沿切向的随机错开 m（约半个扇区：2π·8.6 cm / 32 / 2）
    bool stagger = true;           // 同一步里生成的液团在这一步内随机错开出发时刻，看起来是一股而不是一团
    // ---- 落地：摊开成湿痕，溅起一圈小液滴 ----
    double crownSpeed = 0.6;       // 落地时竖直速度超过它才溅起小液滴 m/s
    double crownDrop = 0.02e-6;    // 溅起的小液滴的平均体积 m³（0.02 mL，等效半径约 1.7 mm）
    int crownMax = 10;             // 一团最多溅起几颗
    double crownFraction = 0.2;    // 溅起的体积占这一团的比例；颗数 = 它 × 团的体积 / crownDrop（至少 1 颗）。
                                   // A+ 的采样点比 crownDrop 还小：颗数按期望值随机取整（可以是 0），每颗约 crownDrop，
                                   // 平均下来溅起的体积仍是 crownFraction，见 Splash::land
    double crownRestitution = 0.35;  // 溅起的速度 = 落地竖直速度 × 它
    double surfaceTension = 0.05;  // 汤的表面张力 N/m（水约 0.072，汤里有油和盐，低一些）：决定落地摊多开
    // ---- 液膜（D086）：碗沿出的汤是一张连着的膜，不是一团团 ----
    bool sheet = false;            // true = 液膜；false = 液团（D085）
    double sheetJitter = 0.08;     // 膜上的点出射速度的随机扰动（比液团小：太乱膜就不平了）
    double sheetTear = 8.0;        // 膜的面积比刚连上时大这么多倍（变薄到 1/它）就破：撕开拉得最长的那条线
    double fringeFraction = 0.15;  // 撕开时，两点各拿出这么多体积甩成小液滴（浪花边上的碎沫）
    int fringeCount = 2;           // 撕开一处甩出几颗
};

// 液滴能碰到的东西（箱子坐标系，原点在箱子中心）
struct SplashWorld {
    double halfWidth = 0.2;   // 箱内半宽（x、z）
    double floorY = -0.19;    // 箱底
    double topY = 0.19;       // 箱口（液滴飞出箱口就当作撞在盖子上：竖直速度清零）
    double rimTopY = -0.129;  // 碗沿顶面的高度
    double lipRadius = 0.086; // 碗沿外缘的半径：液滴从这里出发；低于碗沿时不能进到这个半径里面（碗外壁）
    bool hasTray = true;
    glm::dvec3 trayMin{0.0}, trayMax{0.0};  // 纸盒的外包围盒
    // T024（box.layout = 1）：薯条桶（非空时 hasTray 为假）和可乐杯、塑料盒、盘子。落进桶里、从上面落到盖子或盘子上的
    // 都算「落进纸盒」（被容器接住，trayVolume）；撞到侧面的贴住往下滑到箱底
    const FryBucket* bucket = nullptr;
    std::vector<Frustum> solids;
};

struct SplashParticle {
    glm::dvec3 pos{0.0}, vel{0.0};
    glm::dvec3 prevPos{0.0};  // 上一个物理步结束时的位置（渲染插值用；刚生成的是出发点）
    double volume = 0.0;      // m³
    int generation = 0;       // 0 = 从碗沿洒出来的液团，1 = 落地溅起的小液滴（不再溅），2 = 有盖容器盖缝/孔漏出的液滴（不连回碗沿）
    double age = 0.0;         // 出生以来的时间 s（只给画面用：液团刚离开碗沿时被拉长，之后慢慢变圆、晃动）
    float seed = 0.0f;        // 0..1 的随机数：每团的形状不同（只给画面用）
    // ---- 液膜上的点（D086）：sector ≥ 0 才是 ----
    int sector = -1;          // 从哪个扇区出的
    long long row = 0;        // 第几步出的（同一步、相邻扇区的点在膜上左右相邻；同一扇区、相邻步的点前后相邻）
    uint8_t links = 0;        // 位 0：和右边（sector + 1，同一步）还连着；位 1：和下一行（同一扇区，row + 1）还连着
    float restRight = 0.0f, restDown = 0.0f;  // 两条连线刚连上时的长度 m（0 = 邻居还没出来）
};

class Splash {
public:
    Splash() { reset(); }
    void reset();

    // 推进一个物理步（dt）：先推进已有的液滴，再把这一步的溢出事件变成新液滴（也推进到这一步末尾）。
    // 落地的液滴：toStain 为真时在 stain 上画斑点（D084）；为假时只消失（Q55-B，对比用，湿痕由调用方照 T008 画）。
    // 粒子满了时，放不下的溢出事件调用 stain.deposit()（T008 的解析落点）；toStain 为假时不画（调用方已经画过）。
    void step(const std::vector<SoupSwe::SpillEvent>& events, const glm::dvec3& gEff, double dt,
              const SplashParams& p, const SplashWorld& w, Stain& stain, const StainParams& sp, bool toStain);

    // T026 修订：非碗沿来源的漏液（酸辣粉盖缝、可乐吸管孔），从给定位置和初速放出液滴（generation = 2）
    struct ExternalEvent {
        glm::dvec3 pos{0.0};
        glm::dvec3 vel{0.0};
        double volume = 0.0;
    };
    void emitExternal(const std::vector<ExternalEvent>& leaks, const glm::dvec3& gEff, double dt,
                      const SplashParams& p, const SplashWorld& w, Stain& stain, const StainParams& sp, bool toStain);

    const std::vector<SplashParticle>& particles() const { return m_parts; }
    int alive() const { return static_cast<int>(m_parts.size()); }
    long long spawned() const { return m_spawned; }   // 累计生成的颗数（液团 + 溅起的液滴）
    long long blobsSpawned() const { return m_blobs; } // 其中从碗沿出的液团
    double lastDt() const { return m_lastDt; }         // 上一次 step 的 dt（渲染插值 age 用）
    // 液膜的三角形（每 3 个是 particles() 的下标）：相邻四个点围成的格子，连线没撕开、对角线没拉太长的就画
    void sheetTriangles(const SplashParams& p, std::vector<int>& tris) const;
    int findSheet(int sector, long long row) const;     // 液膜上 (扇区, 行) 那个点的下标，没有返回 -1
    long long tears() const { return m_tears; }          // 累计撕开几处
    int peakAlive() const { return m_peak; }

    // ---- 体积账本 m³ ----
    double emittedVolume() const { return m_emitted; }    // 收到的溢出事件的总体积
    double airVolume() const;                              // 正在空中的
    double landedVolume() const { return m_landed; }      // 落到箱底的
    double trayVolume() const { return m_tray; }          // 落进纸盒的
    double fallbackVolume() const { return m_fallback; }  // 粒子满了、退回解析落点的
    double pendingVolume() const;                          // 还在扇区里攒着、没变成液滴的

    // 一滴从 p0 以速度 v0 在恒定加速度 g 下飞 t 秒（精确的抛体公式，不是欧拉法）
    static void ballistic(glm::dvec3& pos, glm::dvec3& vel, const glm::dvec3& g, double t);
    // A+（D087）的弱邻域作用：第 0 代粒子两两之间推开 / 内聚 / 速度平滑，成对按体积分配、动量守恒，逐对限速。
    // 实现在 splash_neighbors.cpp（按格子排序后二分查找邻居）
    static void relaxVelocities(std::vector<SplashParticle>& particles, const SplashParams& p, double dt);
    // 液团砸到地面后摊开的最大直径 m。Clanet 等（2004）：D_max / D₀ ≈ 0.9·We^¼，We = ρ·v²·D₀ / σ 是韦伯数
    // （惯性和表面张力之比）。D₀ 是体积等效球的直径，v 是落地的竖直速度
    static double spreadDiameter(double volume, double vDown, double surfaceTension);
    // 从高度 y0、竖直速度 vy、竖直加速度 gy 出发，多久之后第一次落到 yFloor（y0 > yFloor）。
    // 在 (0, tMax] 内落不到返回 -1
    static double timeToFloor(double y0, double vy, double gy, double yFloor, double tMax);

private:
    enum class Fate { Flying, Landed, Tray };
    // 推进一滴 t 秒并处理碰撞；落地时 landPos、landVel 是落地瞬间的位置、速度
    Fate advance(SplashParticle& q, const glm::dvec3& g, double t, const SplashWorld& w, glm::dvec3& landPos,
                 glm::dvec3& landVel) const;
    void land(const SplashParticle& q, const glm::dvec3& landPos, const glm::dvec3& landVel, const glm::dvec3& g,
              double tLeft, const SplashParams& p, const SplashWorld& w, Stain& stain, const StainParams& sp,
              bool toStain, std::vector<SplashParticle>& born);
    double blobVolume(const SplashParams& p);  // 下一团的体积：在 [blobMin, blobMax] 里按对数均匀随机
    void emitSheet(int s, double volume, const SplashParams& p, const SplashWorld& w, const glm::dvec3& g, double dt,
                   Stain& stain, const StainParams& sp, bool toStain, std::vector<SplashParticle>& born);
    void tearSheet(const SplashParams& p, std::vector<SplashParticle>& born);  // 拉太开的连线撕开、甩出小液滴
    void reindex();  // 重建 (扇区, 行) → 下标
    double uniform();  // [-1, 1) 的均匀随机数（splitmix64，种子固定，reset 时复位：回放可复现）

    static constexpr int kSectors = 32;          // 碗沿分成几个扇区（每个约 11°、1.7 cm）
    static constexpr double kMinCredit = 1e-13;  // 扇区额度小于它（0.1 nL）当作浮点零头，不出液团
public:
    static constexpr double kDensity = 1000.0;   // 汤的密度 kg/m³（按水算）
private:
    struct Sector {
        double credit = 0.0;                   // 攒着的体积 m³
        double target = 0.0;                   // 下一团要多大 m³：攒够它就出一团（0 = 还没抽）
        double speed = 0.0;                    // 最近一次流出的流速 m/s
        glm::dvec2 dir{1.0, 0.0};              // 最近一次流出的位置方向（单位向量）
    };
    struct SectorAcc {  // 这一步里流进扇区的量
        double volume = 0.0, speedVol = 0.0;
        glm::dvec2 posVol{0.0};
    };

    std::vector<SplashParticle> m_parts;
    std::unordered_map<long long, int> m_index;  // 液膜：(行 × 扇区数 + 扇区) → m_parts 的下标
    long long m_row = 0, m_tears = 0;
    std::array<Sector, kSectors> m_sectors{};
    uint64_t m_rng = 0;
    long long m_spawned = 0, m_blobs = 0;
    double m_lastDt = 0.0;
    int m_peak = 0;
    double m_emitted = 0.0, m_landed = 0.0, m_tray = 0.0, m_fallback = 0.0;
};

}  // namespace box
