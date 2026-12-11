#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <memory>
#include <random>

#include "box/box_input.h"
#include "box/containers.h"

namespace box {

// 薯条 v0（T007）：20 根手写的胶囊刚体，序列冲量求解。算法说明见 docs/algorithms/fries-rigid-body.md。
// 全部在箱子坐标系里（x 右、y 上、z 后，原点在箱子中心），纯 CPU、不依赖 GL，可以单元测试。
// 胶囊的长轴是本体坐标系的 +y。

struct FriesParams {
    int count = 20;              // 根数（reset 时生效）。只用于旧纸盒；有薯条桶时是 bucketStand + looseCount
    double radius = 0.004;       // 胶囊半径 m（reset 时生效）
    double halfLength = 0.036;   // 中段长度的一半 m：总长 = 2·(halfLength + radius) = 8 cm（reset 时生效）
    double mass = 0.004;         // 每根质量 kg（reset 时生效）
    double friction = 0.5;       // 库仑摩擦系数 μ
    double restitution = 0.1;    // 恢复系数 e
    double restThreshold = 0.2;  // 接近速度超过它才反弹 m/s
    double rolling = 0.001;      // 滚动阻力臂 m：滚动力矩上限 = rolling × 法向力
    int iterations = 8;          // 序列冲量迭代次数
    bool warmStart = true;       // 热启动：沿用上一步的冲量（关掉可以看到堆叠明显变软）
    double slop = 0.0005;        // 允许的穿透 m：小于它不修正，保持接触不断开
    double baumgarte = 0.2;      // 每步修正穿透的比例
    double maxPush = 0.2;        // 修正穿透的伪速度上限 m/s
    double margin = 0.002;       // 提前产生接触的距离 m
    double sleepSpeed = 0.02;    // 线速度低于它才可能休眠 m/s
    double sleepSpin = 0.5;      // 角速度低于它才可能休眠 rad/s
    double sleepTime = 0.5;      // 持续这么久就休眠 s
    double wakeGeff = 0.5;       // 等效重力变化超过它就全部叫醒 m/s²
    int seed = 7;                // 撒薯条的随机种子（reset 时生效）
    double settleTime = 2.0;     // 开局前预先落定的时长 s（reset 时生效）
    double variation = 0.0;      // 每根薯条恢复系数、摩擦的随机差异 ±比例（reset 时生效；0 = 20 根完全一样）
    int bucketStand = 29;        // T024 修订：薯条桶里竖着插几根（默认尺寸下桶底正好 29 个格子 = 插满；多出来的横搭在上面；reset 时生效）
    int bucketUpper = 40;        // T024 修订：第 2 层（站在第 1 层顶上、往外张开成一簇）几根；超过格子数的横搭在上面（reset 时生效）
    double fanDeg = 18.0;        // T024 修订：第 2 层最外圈往外张开的角度（度；越靠里越小，碰到桶壁会自动收回）
    int looseCount = 12;         // T024 修订：最上面再杂乱地斜插几根，最容易掉（reset 时生效）。有桶时 count 不用
};

// 静态碰撞体的摆放（由 BoxGeometry 和 fries.tray_* 得到）
struct FriesLayout {
    double boxHalfWidth = 0.20;  // 箱内半宽（x 和 z）
    double floorY = -0.19;
    double ceilingY = 0.19;  // 箱顶当作有盖子（P4）
    bool hasBowl = true;
    double bowlRadius = 0.086;  // 碗当作实心圆柱（P5）：半径取碗口外沿
    double bowlTopY = -0.129;
    double trayCenterX = 0.135;  // 纸盒中心
    double trayCenterZ = 0.0;
    double trayWidth = 0.07;    // 内宽（x）
    double trayLength = 0.11;   // 内长（z）
    double trayHeight = 0.05;   // 内高（从盒底上表面算起）
    double trayWall = 0.003;    // 纸板厚度
    // T024（box.layout = 1）：非空时用 B 样条薯条桶代替上面的方纸盒（tray* 不再起作用），薯条竖着插在桶里（D091）
    std::shared_ptr<const FryBucket> bucket;
    std::vector<Frustum> extraSolids;  // T024：可乐杯、塑料盒、盘子（固定不动的锥台）
    // T026：一局里薯条桶被拿走以后，薯条既不在桶里也不在旧纸盒里：noTray = true 时不建纸盒的 5 块板
    bool noTray = false;
    // T026：盘子当「托盘」（煎饺）。on = true 时摆在盘心，碰撞用盘子的真实剖面（盘心下凹、外圈翘起的盘沿，绕竖轴转一圈），
    // 代替 extraSolids 里那个实心锥台。「在盘子里」= 质心离盘心的水平距离 < 盘沿内缘、且不低于盘心
    struct Plate {
        bool on = false;
        double cx = 0.0, cz = 0.0;
        double r = 0.06;      // 盘沿外半径
        double floorY = -0.19;  // 盘子放在哪个高度（箱底）
        double topY = 0.0;    // 盘心上表面的高度（煎饺躺在这里）
        double inner = 0.056;  // 盘沿内缘的半径：质心在它以内才算在盘子里
        std::vector<glm::dvec2> section;  // 剖面多边形 (ρ, 离箱底的高度)，第一条边在轴上（ρ = 0）
    } plate;
};

struct FriesAabb {
    glm::dvec3 min{0.0}, max{0.0};
};

// T026：绕竖轴转一圈的实体（盘子）的有符号距离。section 是 (ρ, 高度) 平面里的剖面多边形，轴上的边（ρ = 0）不算表面。
// 先在剖面里求点到多边形的有符号距离（Inigo Quilez 的 sdPolygon：最近边 + 穿越次数判断里外），再转回三维
double dishDistance(const glm::dvec2& center, double floorY, const std::vector<glm::dvec2>& section, const glm::dvec3& p,
                    glm::dvec3& outPoint, glm::dvec3& outNormal);

// 纸盒的 5 块板：[0] 盒底，[1..4] 四壁。渲染和碰撞用同一份数据。T024 的薯条桶布局（l.bucket 非空）返回空
std::vector<FriesAabb> friesTrayPieces(const FriesLayout& l);

struct FriesBody {
    glm::dvec3 pos{0.0};
    glm::dquat rot{1.0, 0.0, 0.0, 0.0};
    glm::dvec3 vel{0.0};
    glm::dvec3 angVel{0.0};
    double sleepTimer = 0.0;
    bool asleep = false;
    // T012 修订 1（D052）：每根薯条的恢复系数、摩擦各乘一个随机倍数（1 ± fries.variation），reset 时定下来
    double eScale = 1.0, muScale = 1.0;
};

// 两条线段的最近点：返回线段参数 s、t ∈ [0,1]（Ericson《Real-Time Collision Detection》§5.1.9）
void closestSegmentSegment(const glm::dvec3& p1, const glm::dvec3& q1, const glm::dvec3& p2, const glm::dvec3& q2,
                           double& s, double& t);

// 点到盒子的有符号距离（外部为正、内部为负）。outPoint 是表面最近点，outNormal 是朝外的单位法线
double signedDistanceAabb(const FriesAabb& box, const glm::dvec3& p, glm::dvec3& outPoint, glm::dvec3& outNormal);

class Fries {
public:
    // 撒薯条并预先落定（P7）。同样的参数和种子，结果完全相同
    void reset(const FriesLayout& layout, const FriesParams& p);
    // 推进 dt（内部按 240 Hz 切子步）
    void step(const BoxInput& in, const FriesParams& p, double dt);
    // T026：换静态碰撞体（拿走了桶、碗、某个容器），物体原地不动、全部叫醒；接触缓存清空（碰撞体的下标变了）
    void setLayout(const FriesLayout& layout);
    // T026：拿走「在容器里」的那些（顾客拿走了这一单）；掉在外面的留下来。返回拿走了几个
    int removeHeld();

    const std::vector<FriesBody>& bodies() const { return m_bodies; }
    const std::vector<FriesBody>& prevBodies() const { return m_prev; }  // 上一个物理步的状态（渲染插值用）
    std::vector<FriesBody>& bodiesForTest() { return m_bodies; }
    const FriesLayout& layout() const { return m_layout; }
    double radius() const { return m_radius; }
    double halfLength() const { return m_halfLen; }

    bool isInTray(const FriesBody& b) const;  // P6：质心的水平位置在纸盒内底范围内（T024：在桶的截面里）
    int inTrayCount() const;
    double fraction() const;       // 完好度 = 盒内根数 / 总数
    double kineticEnergy() const;  // 总动能 J（箱子坐标系里）
    // 所有薯条里质心最高的那根，离纸盒盒底上表面多高 m（T012 只读统计：薯条被颠起多高。静止时最上层约 2 cm）
    double topAboveTrayFloor() const;
    // 各根薯条竖直速度的标准差 m/s（T012 只读统计：整盘一起跳时接近 0，散开时变大）
    double verticalSpeedSpread() const;
    int awakeCount() const;
    double maxPenetration() const { return m_maxPenetration; }  // 最近一个子步的最大穿透 m
    int contactCount() const { return static_cast<int>(m_contacts.size()); }

private:
    struct Contact {
        int a = 0, b = -1;  // b < 0 表示静态碰撞体
        uint64_t key = 0;   // 热启动匹配：哪两个物体 + 哪个特征
        glm::dvec3 n{0.0}, t1{0.0}, t2{0.0};  // 法线（从 b 指向 a）和两个切向
        glm::dvec3 ra{0.0}, rb{0.0};          // 质心到接触点
        double sep = 0.0;                     // 间隙（负数是穿透）
        double vnPre = 0.0;                   // 施加本步外力之前的法向相对速度
        double massN = 0.0, massT1 = 0.0, massT2 = 0.0;
        double target = 0.0;                  // 法向速度的下限
        double jn = 0.0, jt1 = 0.0, jt2 = 0.0, jp = 0.0;  // 累积冲量（jp 是位置修正用的伪冲量）
        glm::dvec3 jr{0.0};                   // 累积的滚动阻力冲量矩
        glm::dmat3 rollMass{1.0};
    };
    // 一个接触的材料倍数：碰静态物体时取这根薯条的，两根薯条之间取平均
    double pairScale(const Contact& c, double FriesBody::*m) const {
        const double s = m_bodies[static_cast<size_t>(c.a)].*m;
        return c.b >= 0 ? 0.5 * (s + m_bodies[static_cast<size_t>(c.b)].*m) : s;
    }
    struct CachedImpulse {
        uint64_t key = 0;
        double jn = 0.0;
        glm::dvec3 jt{0.0}, jr{0.0};
    };
    struct Solid {
        // 静态碰撞体的种类：AABB（箱壁、旧纸盒）、竖直圆柱（碗）、T024 的桶壁、桶底、锥台（杯、盒、盘）
        enum Kind { kBox, kCylinder, kBucketWall, kBucketBottom, kFrustum, kDish } kind = kBox;  // kDish：T026 煎饺的盘子
        FriesAabb box;
        double cx = 0.0, cz = 0.0, radius = 0.0, y0 = 0.0, y1 = 0.0;
        Frustum frustum;
    };

    // T024（D091 及修订）：薯条竖着插进桶里——第 1 层在桶底排成六角格子，每根按离中心的远近往外张开一点（顺着桶壁的斜度）；
    // 第 2 层站在第 1 层顶上（错开半格），越靠外张得越开，伸出桶沿散成一簇；
    // 格子放不下的横搭在上面；最后再杂乱地插 looseCount 根（人：「实际薯条会在这些上面杂乱地再插一把」）。
    // 之后照常预先落定
    void placeInBucket(const FriesParams& p, std::mt19937& gen);
    // T026：煎饺在盘面上排成 2 行 × 3 个（长轴沿 z），多出来的叠在上面一层
    void placeOnPlate(const FriesParams& p, std::mt19937& gen);
    void buildSolids();  // 按 m_layout 建静态碰撞体（reset 和 setLayout 共用）
    void substep(const BoxInput& in, const FriesParams& p, double h);
    void collide(const FriesParams& p, double h);
    void collideSolid(int i, int solidIndex, const Solid& s, double margin);
    void collidePair(int i, int j, double margin);
    void solve(const FriesParams& p, double h);
    glm::dmat3 worldInvInertia(const FriesBody& b) const;
    double solidDistance(const Solid& s, const glm::dvec3& p, glm::dvec3& q, glm::dvec3& n) const;

    FriesLayout m_layout;
    std::vector<Solid> m_solids;
    std::vector<FriesBody> m_bodies, m_prev;
    std::vector<Contact> m_contacts;
    std::vector<CachedImpulse> m_cache;
    // 解算时的临时数组（留着内存反复用）
    std::vector<glm::dvec3> m_v, m_w, m_pv, m_pw;
    std::vector<double> m_invM, m_reach;
    std::vector<char> m_inContact;
    std::vector<glm::dmat3> m_invI;
    double m_radius = 0.004, m_halfLen = 0.036, m_mass = 0.004;
    double m_invIxx = 1.0, m_invIyy = 1.0;  // 本体系转动惯量的倒数：xx = zz（横轴），yy（长轴）
    glm::dvec3 m_refGeff{0.0, -9.81, 0.0};  // 上次叫醒时的等效重力
    double m_maxPenetration = 0.0;
};

}  // namespace box
