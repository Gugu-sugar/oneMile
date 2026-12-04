#include "game/clutter_fx.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <glm/gtc/matrix_transform.hpp>

#include "core/tuning.h"
#include "gfx/frustum.h"

namespace game {
namespace {

using ride::ClutterKind;
using Prim = ClutterRenderer::Prim;
using Part = ClutterRenderer::Part;

constexpr float kPi = 3.14159265358979f;
// tuning 键名里的种类名（路边摊不动，没有质量和减速度）
constexpr const char* kKey[ride::kClutterKinds] = {"bike", "cone", "barrier", "stall", "stool", "carton", "bin", "bag"};

// ---- 配色（只是画面，不进 tuning；和车漆一样写在渲染层）----
constexpr glm::vec3 kBike[4] = {{0.95f, 0.72f, 0.10f}, {0.95f, 0.42f, 0.10f}, {0.15f, 0.42f, 0.85f}, {0.35f, 0.72f, 0.30f}};
constexpr glm::vec3 kRubber(0.06f, 0.06f, 0.07f);
constexpr glm::vec3 kConeOrange(1.0f, 0.38f, 0.05f);
constexpr glm::vec3 kWhite(0.93f, 0.93f, 0.91f);
constexpr glm::vec3 kRed(0.85f, 0.15f, 0.10f);
constexpr glm::vec3 kGrey(0.25f, 0.26f, 0.28f);
constexpr glm::vec3 kAwning[6] = {{0.80f, 0.15f, 0.12f}, {0.15f, 0.35f, 0.75f}, {0.20f, 0.55f, 0.30f},
                                  {0.92f, 0.50f, 0.12f}, {0.92f, 0.80f, 0.20f}, {0.50f, 0.25f, 0.60f}};
constexpr glm::vec3 kSteel(0.60f, 0.62f, 0.64f);
constexpr glm::vec3 kGoods[3] = {{0.85f, 0.20f, 0.15f}, {0.30f, 0.65f, 0.20f}, {0.95f, 0.60f, 0.10f}};
constexpr glm::vec3 kStool[2] = {{0.85f, 0.15f, 0.12f}, {0.15f, 0.38f, 0.80f}};
constexpr glm::vec3 kCarton[3] = {{0.66f, 0.50f, 0.32f}, {0.74f, 0.60f, 0.40f}, {0.58f, 0.43f, 0.27f}};
constexpr glm::vec3 kTape(0.86f, 0.80f, 0.62f);
// 分类垃圾桶：可回收蓝、厨余绿、有害红、其他灰
constexpr glm::vec3 kBin[4] = {{0.12f, 0.38f, 0.72f}, {0.18f, 0.55f, 0.25f}, {0.78f, 0.15f, 0.12f}, {0.38f, 0.40f, 0.43f}};
constexpr glm::vec3 kBag(0.08f, 0.08f, 0.09f);

constexpr int kSides = 12;       // 圆柱、圆锥的边数
constexpr float kConeTop = 0.12f;  // 单位圆锥台：底半径 0.5，顶半径 0.5 × 它

// 单位圆柱（kTop = 1）或圆锥台：轴沿 y，y ∈ [−0.5, 0.5]，底半径 0.5。侧面每条棱两侧的顶点分开存法线不平滑：
// 低多边形的味道，也省得算平均法线
void frustumData(float topScale, std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    const float r0 = 0.5f, r1 = 0.5f * topScale;
    const float slope = (r0 - r1);  // 侧面法线的 y 分量 ∝ (r0 − r1) / 高度（高度 = 1）
    for (int i = 0; i < kSides; ++i) {
        const float a0 = 2.0f * kPi * static_cast<float>(i) / kSides, a1 = 2.0f * kPi * static_cast<float>(i + 1) / kSides;
        const float am = 0.5f * (a0 + a1);
        const glm::vec3 n = glm::normalize(glm::vec3(std::cos(am), slope, std::sin(am)));
        const auto base = static_cast<uint32_t>(v.size());
        v.push_back({{r0 * std::cos(a0), -0.5f, r0 * std::sin(a0)}, n});
        v.push_back({{r0 * std::cos(a1), -0.5f, r0 * std::sin(a1)}, n});
        v.push_back({{r1 * std::cos(a1), 0.5f, r1 * std::sin(a1)}, n});
        v.push_back({{r1 * std::cos(a0), 0.5f, r1 * std::sin(a0)}, n});
        // 从外面看逆时针：底边 a0 → a1 → 顶边（角度往 +z 转，外法线朝外，所以要反着连）
        idx.insert(idx.end(), {base, base + 2, base + 1, base, base + 3, base + 2});
    }
    // 两个盖子：扇形
    for (int cap = 0; cap < 2; ++cap) {
        const float y = cap == 0 ? -0.5f : 0.5f, r = cap == 0 ? r0 : r1;
        const glm::vec3 n(0.0f, cap == 0 ? -1.0f : 1.0f, 0.0f);
        const auto c = static_cast<uint32_t>(v.size());
        v.push_back({{0.0f, y, 0.0f}, n});
        for (int i = 0; i < kSides; ++i) {
            const float a = 2.0f * kPi * static_cast<float>(i) / kSides;
            v.push_back({{r * std::cos(a), y, r * std::sin(a)}, n});
        }
        for (int i = 0; i < kSides; ++i) {
            const uint32_t p0 = c + 1 + static_cast<uint32_t>(i), p1 = c + 1 + static_cast<uint32_t>((i + 1) % kSides);
            if (cap == 0) idx.insert(idx.end(), {c, p0, p1});
            else idx.insert(idx.end(), {c, p1, p0});
        }
    }
}

glm::mat4 T(float x, float y, float z) { return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z)); }
glm::mat4 S(float x, float y, float z) { return glm::scale(glm::mat4(1.0f), glm::vec3(x, y, z)); }
glm::mat4 RotZ90() { return glm::rotate(glm::mat4(1.0f), kPi * 0.5f, glm::vec3(0.0f, 0.0f, 1.0f)); }

struct Builder {
    std::vector<Part>& out;
    // 盒子：中心 (x, y, z)、尺寸 (sx, sy, sz)
    void box(float x, float y, float z, float sx, float sy, float sz, const glm::vec3& c) {
        out.push_back({Prim::Cube, T(x, y, z) * S(sx, sy, sz), c});
    }
    // 竖着的圆柱 / 圆锥台：直径 dx、dz，高 h
    void cyl(float x, float y, float z, float dx, float h, float dz, const glm::vec3& c) {
        out.push_back({Prim::Cylinder, T(x, y, z) * S(dx, h, dz), c});
    }
    void cone(float x, float y, float z, float dx, float h, float dz, const glm::vec3& c) {
        out.push_back({Prim::Cone, T(x, y, z) * S(dx, h, dz), c});
    }
    // 轮子：轴沿 x 的圆柱（先缩放成直径 d、厚 w，再绕 z 转 90° 把轴从 y 转到 x）
    void wheel(float x, float y, float z, float d, float w, const glm::vec3& c) {
        out.push_back({Prim::Cylinder, T(x, y, z) * RotZ90() * S(d, w, d), c});
    }
};

// 一件杂物的部件。局部坐标：x 右（宽）、y 上（地面 y = 0）、z 后（长）；车头 / 正面朝 −z
void buildParts(ClutterKind k, std::uint8_t var, float len, float wid, float h, std::vector<Part>& out) {
    Builder b{out};
    switch (k) {
        case ClutterKind::Bike: {  // 共享单车：两个轮子、车架、座、车把、车筐
            const glm::vec3 c = kBike[var % 4];
            b.wheel(0.0f, 0.3f, 0.55f, 0.6f, 0.06f, kRubber);
            b.wheel(0.0f, 0.3f, -0.55f, 0.6f, 0.06f, kRubber);
            b.box(0.0f, 0.62f, -0.08f, 0.05f, 0.05f, 0.80f, c);   // 上管
            b.box(0.0f, 0.32f, 0.28f, 0.05f, 0.05f, 0.52f, c);    // 后下叉
            b.box(0.0f, 0.58f, 0.25f, 0.05f, 0.56f, 0.05f, c);    // 座管
            b.box(0.0f, 0.62f, -0.52f, 0.05f, 0.70f, 0.05f, c);   // 前叉
            b.box(0.0f, 0.63f, 0.55f, 0.09f, 0.03f, 0.42f, c);    // 后挡泥板
            b.box(0.0f, 0.88f, 0.25f, 0.16f, 0.06f, 0.28f, kRubber);   // 车座
            b.box(0.0f, 0.97f, -0.52f, 0.58f, 0.04f, 0.04f, kRubber);  // 车把
            b.box(0.0f, 0.84f, -0.74f, 0.34f, 0.22f, 0.24f, c);        // 车筐
            break;
        }
        case ClutterKind::Cone: {  // 雪糕筒：黑色方底座 + 橙色圆锥 + 一圈白色反光带
            b.box(0.0f, 0.02f, 0.0f, 0.4f, 0.04f, 0.4f, kRubber);
            b.cone(0.0f, 0.37f, 0.0f, 0.34f, 0.66f, 0.34f, kConeOrange);
            b.cyl(0.0f, 0.40f, 0.0f, 0.19f, 0.10f, 0.19f, kWhite);
            break;
        }
        case ClutterKind::Barrier: {  // 施工围挡：两个底座、两根立柱、白板 + 两道红条
            for (float z : {-0.85f, 0.85f}) b.box(0.0f, 0.04f, z, 0.2f, 0.08f, 0.3f, kGrey);
            for (float z : {-0.95f, 0.95f}) b.box(0.0f, 0.5f, z, 0.06f, 0.92f, 0.06f, kGrey);
            b.box(0.0f, 0.62f, 0.0f, 0.05f, 0.70f, 1.84f, kWhite);
            b.box(0.0f, 0.45f, 0.0f, 0.06f, 0.12f, 1.84f, kRed);
            b.box(0.0f, 0.78f, 0.0f, 0.06f, 0.12f, 1.84f, kRed);
            break;
        }
        case ClutterKind::Stall: {  // 路边摊（局部 x 沿路 = 长，z 朝里 = 宽，正面朝 −z 也就是路中间）
            const float L = len, W = wid;
            b.box(0.0f, 0.45f, 0.0f, L - 0.1f, 0.9f, W - 0.1f, kSteel);     // 推车柜
            b.box(0.0f, 0.92f, 0.0f, L, 0.04f, W, kWhite);                 // 台面
            for (int i = 0; i < 3; ++i)                                     // 台面上三筐货
                b.box(-0.6f + 0.6f * static_cast<float>(i), 1.01f, -0.15f, 0.5f, 0.14f, 0.4f, kGoods[(i + var) % 3]);
            for (float x : {-L * 0.5f + 0.05f, L * 0.5f - 0.05f})          // 四根棚柱
                for (float z : {-W * 0.5f + 0.05f, W * 0.5f - 0.05f}) b.box(x, 1.55f, z, 0.05f, 1.25f, 0.05f, kGrey);
            b.box(0.0f, h - 0.03f, -0.1f, L + 0.2f, 0.06f, W + 0.3f, kAwning[var % 6]);  // 遮阳棚
            b.box(0.0f, h - 0.16f, -0.1f - (W + 0.3f) * 0.5f, L + 0.2f, 0.22f, 0.03f, kWhite);  // 棚檐
            break;
        }
        case ClutterKind::Stool: {  // 塑料凳：凳面 + 四条腿
            const glm::vec3 c = kStool[var % 2];
            b.box(0.0f, 0.43f, 0.0f, 0.36f, 0.05f, 0.36f, c);
            for (float x : {-0.14f, 0.14f})
                for (float z : {-0.14f, 0.14f}) b.box(x, 0.2f, z, 0.05f, 0.4f, 0.05f, c);
            break;
        }
        case ClutterKind::Carton: {  // 纸箱：每个尺寸不同；顶上一条胶带
            b.box(0.0f, h * 0.5f, 0.0f, wid, h, len, kCarton[var % 3]);
            b.box(0.0f, h + 0.003f, 0.0f, 0.07f, 0.006f, len + 0.004f, kTape);
            break;
        }
        case ClutterKind::Bin: {  // 分类垃圾桶：桶身、深一点的盖子、后面两个轮子、正面白色标签
            const glm::vec3 c = kBin[var % 4];
            b.box(0.0f, 0.47f, 0.02f, 0.62f, 0.86f, 0.52f, c);
            b.box(0.0f, 0.935f, 0.0f, 0.68f, 0.07f, 0.60f, c * 0.7f);
            for (float x : {-0.25f, 0.25f}) b.wheel(x, 0.08f, 0.24f, 0.16f, 0.06f, kRubber);
            b.box(0.0f, 0.62f, -0.245f, 0.26f, 0.26f, 0.01f, kWhite);
            break;
        }
        case ClutterKind::Bag: {  // 黑色垃圾袋：鼓鼓的一团 + 收口 + 扎口的结
            b.cyl(0.0f, 0.15f, 0.0f, 0.46f, 0.30f, 0.42f, kBag);
            b.cone(0.0f, 0.36f, 0.0f, 0.36f, 0.14f, 0.32f, kBag);
            b.box(0.0f, 0.45f, 0.0f, 0.07f, 0.06f, 0.07f, kBag);
            break;
        }
    }
}

glm::mat4 itemFrame(const glm::dvec2& pos, double ground, double yaw) {
    // 模型的车头 / 正面朝 −z。绕 y 转 yaw 把 (0, 0, −1) 转到 (−sin yaw, 0, −cos yaw) = Body2::fwd()
    return glm::translate(glm::mat4(1.0f), glm::vec3(static_cast<float>(pos.x), static_cast<float>(ground),
                                                     static_cast<float>(pos.y))) *
           glm::rotate(glm::mat4(1.0f), static_cast<float>(yaw), glm::vec3(0.0f, 1.0f, 0.0f));
}

}  // namespace

void defClutterTuning() {
    auto& t = core::Tuning::instance();
    const ride::ClutterParams p;
    t.def("clutter.enabled", 1.0, 0.0, 1.0, "1 = 有占道杂物（T017）；0 = 一件都没有（回归用）");
    t.def("clutter.minor_groups", p.minorGroups, 0.0, 5.0, "小路每段路平均几组杂物（两侧合计；design：小路又窄又乱；1.2 → 2.0，人定，D069）");
    t.def("clutter.major_groups", p.majorGroups, 0.0, 5.0, "大路每段路平均几组杂物");
    static const char* kGroupKey[ride::kClutterGroups] = {"w_bikes", "w_works", "w_stall", "w_bins", "w_cartons"};
    static const char* kGroupName[ride::kClutterGroups] = {"一排单车", "施工区（围挡 + 雪糕筒）", "路边摊（+ 凳子、纸箱）",
                                                           "垃圾点（垃圾桶 + 垃圾袋）", "纸箱堆"};
    for (int g = 0; g < ride::kClutterGroups; ++g)
        t.def(std::string("clutter.") + kGroupKey[g], p.groupWeight[static_cast<size_t>(g)], 0.0, 1.0,
              std::string("抽到「") + kGroupName[g] + "」的相对权重");
    t.def("clutter.bike_min", p.bikeMin, 1.0, 12.0, "一排单车最少几辆");
    t.def("clutter.bike_max", p.bikeMax, 1.0, 12.0, "一排单车最多几辆");
    t.def("clutter.bin_min", p.binMin, 1.0, 6.0, "垃圾点最少几个桶");
    t.def("clutter.bin_max", p.binMax, 1.0, 6.0, "垃圾点最多几个桶");
    t.def("clutter.carton_min", p.cartonMin, 1.0, 12.0, "纸箱堆最少几个");
    t.def("clutter.carton_max", p.cartonMax, 1.0, 12.0, "纸箱堆最多几个");
    static const char* kKindName[ride::kClutterKinds] = {"单车", "雪糕筒", "围挡", "", "塑料凳", "纸箱（最大的）", "垃圾桶", "垃圾袋"};
    for (int k = 0; k < ride::kClutterKinds; ++k) {
        if (static_cast<ClutterKind>(k) == ClutterKind::Stall) continue;
        t.def(std::string("clutter.mass_") + kKey[k], p.mass[static_cast<size_t>(k)], 0.2, 200.0,
              std::string(kKindName[k]) + "的质量 kg（D059：越重越难撞开，玩家自己的 |Δv| ≥ ride.crash_speed 算撞车）");
    }
    t.def("clutter.mass_carton_min", p.cartonMassMin, 0.2, 50.0, "最小的纸箱的质量 kg（纸箱按体积在它和 mass_carton 之间）");
    for (int k = 0; k < ride::kClutterKinds; ++k) {
        if (static_cast<ClutterKind>(k) == ClutterKind::Stall) continue;
        std::string name = kKindName[k];
        if (static_cast<ClutterKind>(k) == ClutterKind::Carton) name = "纸箱";
        t.def(std::string("clutter.decel_") + kKey[k], p.decel[static_cast<size_t>(k)], 0.5, 20.0,
              name + "被撞开后的滑行减速度 m/s²（地面摩擦；滑出距离 = v² / 2a）");
    }
    t.def("clutter.restitution", p.restitution, 0.0, 1.0, "碰撞恢复系数 e（玩家、汽车、杂物之间和杂物撞墙）");
    t.def("clutter.friction", p.friction, 0.0, 2.0, "碰撞时接触面的库仑摩擦系数（擦边撞时决定杂物转多快）");
    t.def("clutter.spin_decel", p.spinDecel, 0.0, 50.0, "杂物打转的角减速度 rad/s²");
    t.def("clutter.junction_clear_m", p.junctionClear, 0.0, 30.0, "杂物离路口方块边至少多远 m（停止线、灯杆都在这里面）");
    t.def("clutter.spawn_clear_m", p.spawnClear, 0.0, 100.0, "杂物离出生点至少多远 m");
    t.def("clutter.spot_clear_m", p.spotClear, 0.0, 30.0, "杂物离当前这一单的起点和目的地至少多远 m（delivery，每单开始时重新摆，D067）");
    t.def("clutter.event_clear_m", p.eventClear, 0.0, 10.0, "杂物离减速带、坑洼、井盖至少多远 m");
    t.def("clutter.group_gap_m", p.groupGap, 0.0, 20.0, "同一侧相邻两组杂物至少隔多远 m");
    t.def("clutter.min_free_m", p.minFree, 1.0, 10.0, "每个横截面至少留多宽的通路 m（两侧杂物之间）");
    t.def("clutter.lane_band_m", p.laneBand, 0.0, 10.0, "大路上离中线这么近的是车道带，杂物不伸进来 m");
    t.def("clutter.minor_middle", 1.0, 0.0, 1.0, "1 = 小路上的单车排、施工区、纸箱堆摆在路中间附近（D068）；0 = 都贴路缘（T017 原样）");
    t.def("clutter.mid_free_m", p.midFree, 1.0, 4.0, "摆在小路中间的组，两侧各至少留多宽的通路 m（小路宽 8 m）");
    t.def("clutter.mid_jitter_m", p.midJitter, 0.0, 3.0, "摆在小路中间的组，中心随机偏离中线最多多少 m");
    t.def("clutter.draw_dist", 150.0, 20.0, 600.0, "离玩家多远以外的杂物不画 m（只影响画面）");
}

ride::ClutterParams readClutterTuning() {
    const auto& t = core::Tuning::instance();
    ride::ClutterParams p;
    p.enabled = t.f("clutter.enabled") > 0.5;
    p.minorGroups = t.f("clutter.minor_groups");
    p.majorGroups = t.f("clutter.major_groups");
    static const char* kGroupKey[ride::kClutterGroups] = {"w_bikes", "w_works", "w_stall", "w_bins", "w_cartons"};
    for (int g = 0; g < ride::kClutterGroups; ++g)
        p.groupWeight[static_cast<size_t>(g)] = t.f(std::string("clutter.") + kGroupKey[g]);
    auto I = [&](const char* k) { return static_cast<int>(std::lround(t.f(k))); };
    p.bikeMin = I("clutter.bike_min");
    p.bikeMax = std::max(p.bikeMin, I("clutter.bike_max"));
    p.binMin = I("clutter.bin_min");
    p.binMax = std::max(p.binMin, I("clutter.bin_max"));
    p.cartonMin = I("clutter.carton_min");
    p.cartonMax = std::max(p.cartonMin, I("clutter.carton_max"));
    for (int k = 0; k < ride::kClutterKinds; ++k) {
        if (static_cast<ClutterKind>(k) == ClutterKind::Stall) continue;
        p.mass[static_cast<size_t>(k)] = t.f(std::string("clutter.mass_") + kKey[k]);
        p.decel[static_cast<size_t>(k)] = t.f(std::string("clutter.decel_") + kKey[k]);
    }
    p.cartonMassMin = std::min(t.f("clutter.mass_carton_min"), p.mass[static_cast<size_t>(ClutterKind::Carton)]);
    p.restitution = t.f("clutter.restitution");
    p.friction = t.f("clutter.friction");
    p.spinDecel = t.f("clutter.spin_decel");
    p.junctionClear = t.f("clutter.junction_clear_m");
    p.spawnClear = t.f("clutter.spawn_clear_m");
    p.spotClear = t.f("clutter.spot_clear_m");
    p.eventClear = t.f("clutter.event_clear_m");
    p.groupGap = t.f("clutter.group_gap_m");
    p.minFree = t.f("clutter.min_free_m");
    p.laneBand = t.f("clutter.lane_band_m");
    p.minorMiddle = t.f("clutter.minor_middle") > 0.5;
    p.midFree = t.f("clutter.mid_free_m");
    p.midJitter = t.f("clutter.mid_jitter_m");
    return p;
}

void ClutterRenderer::setLayout(const ride::ClutterLayout& layout, const ride::RoadSurface& road) {
    m_parts.clear();
    m_first.clear();
    m_count.clear();
    m_radius.clear();
    m_halfH.clear();
    for (const ride::ClutterItem& it : layout.items) {
        m_first.push_back(static_cast<int>(m_parts.size()));
        buildParts(it.kind, it.variant, static_cast<float>(it.len), static_cast<float>(it.wid), static_cast<float>(it.height),
                   m_parts);
        m_count.push_back(static_cast<int>(m_parts.size()) - m_first.back());
        // 包围球：长宽高的半对角线，再加 0.15 m 余量（车把、轮子、盖子比碰撞盒宽一点）
        m_radius.push_back(0.5f * static_cast<float>(std::sqrt(it.len * it.len + it.wid * it.wid + it.height * it.height)) +
                           0.15f);
        m_halfH.push_back(0.5f * static_cast<float>(it.height));
    }
    // 路边摊：不动，部件的世界矩阵现在就算好
    m_stallInst.clear();
    m_stallFirst.clear();
    m_stallCount.clear();
    m_stallSphere.clear();
    const ride::ClutterShape sh = ride::clutterShape(ClutterKind::Stall);
    std::vector<Part> parts;
    for (const ride::ClutterStall& s : layout.stalls) {
        parts.clear();
        buildParts(ClutterKind::Stall, s.variant, static_cast<float>(sh.len), static_cast<float>(sh.wid),
                   static_cast<float>(sh.height), parts);
        const glm::dvec2 c = s.box.center();
        const double ground = road.height(c);
        const glm::mat4 M = itemFrame(c, ground, s.yaw);
        m_stallFirst.push_back(static_cast<int>(m_stallInst.size()));
        for (const Part& p : parts) m_stallInst.push_back({p.prim, {M * p.local, p.color}});
        m_stallCount.push_back(static_cast<int>(parts.size()));
        m_stallSphere.emplace_back(static_cast<float>(c.x), static_cast<float>(ground + sh.height * 0.5),
                                   static_cast<float>(c.y), 0.5f * static_cast<float>(std::sqrt(
                                                                       sh.len * sh.len + sh.wid * sh.wid + sh.height * sh.height)) + 0.3f);
    }
    // 俯视图的标记：每组一块，盖住这一组所有杂物（外扩 1.5 m），高 3 m
    static const glm::vec3 kMarker[ride::kClutterGroups] = {
        {1.0f, 0.85f, 0.1f}, {1.0f, 0.25f, 0.1f}, {0.7f, 0.2f, 0.9f}, {0.2f, 0.85f, 0.3f}, {0.55f, 0.35f, 0.15f}};
    struct Ext {
        glm::dvec2 lo{1e18}, hi{-1e18};
        int type = -1;
    };
    std::vector<Ext> ext;
    auto grow = [&](int id, int type, const glm::dvec2& lo, const glm::dvec2& hi) {
        if (id < 0) return;
        if (static_cast<size_t>(id) >= ext.size()) ext.resize(static_cast<size_t>(id) + 1);
        Ext& e = ext[static_cast<size_t>(id)];
        e.lo = glm::min(e.lo, lo);
        e.hi = glm::max(e.hi, hi);
        if (e.type < 0 || type == static_cast<int>(ride::ClutterGroup::Stall)) e.type = type;
    };
    for (size_t i = 0; i < layout.items.size() && i < layout.bodies.size(); ++i) {
        const ride::Body2& b = layout.bodies[i];
        const double r = std::sqrt(b.halfLen * b.halfLen + b.halfWid * b.halfWid);
        grow(layout.items[i].groupId, static_cast<int>(layout.items[i].group), b.pos - glm::dvec2(r), b.pos + glm::dvec2(r));
    }
    for (const ride::ClutterStall& s : layout.stalls)
        grow(s.groupId, static_cast<int>(ride::ClutterGroup::Stall), s.box.min, s.box.max);
    m_markers.clear();
    for (const Ext& e : ext) {
        if (e.type < 0) continue;
        const glm::dvec2 c = (e.lo + e.hi) * 0.5, sz = e.hi - e.lo + glm::dvec2(3.0);
        gfx::InstanceData d;
        d.model = T(static_cast<float>(c.x), 1.5f, static_cast<float>(c.y)) * S(static_cast<float>(sz.x), 3.0f, static_cast<float>(sz.y));
        d.color = kMarker[e.type];
        m_markers.push_back(d);
    }
}

void ClutterRenderer::draw(gfx::Shader& sh, const ride::ClutterWorld& w, const ride::RoadSurface& road, double alpha,
                           const glm::mat4& cullViewProj, const glm::dvec2& player, double drawDist, bool overview) {
    if (!m_tried) {
        m_tried = true;
        std::vector<gfx::Vertex> v;
        std::vector<uint32_t> i;
        gfx::Mesh::cubeData(v, i);
        m_mesh[0].create(v, i);
        frustumData(1.0f, v, i);
        m_mesh[1].create(v, i);
        frustumData(kConeTop, v, i);
        m_mesh[2].create(v, i);
    }
    const gfx::Frustum fr(cullViewProj);
    for (auto& f : m_frame) f.clear();
    int visible = 0;
    const double d2 = drawDist * drawDist;
    const auto& bodies = w.bodies();
    const auto& prevPos = w.prevPos();
    const auto& prevYaw = w.prevYaw();
    for (size_t i = 0; i < bodies.size() && i < m_first.size(); ++i) {
        const ride::Body2& b = bodies[i];
        glm::dvec2 pos = b.pos;
        double yaw = b.yaw;
        if (i < prevPos.size()) {
            // 插值：位置线性，角度直接线性（杂物的 yaw 是连续积分出来的，不会在 ±π 处跳）
            pos = prevPos[i] + (b.pos - prevPos[i]) * alpha;
            yaw = prevYaw[i] + (b.yaw - prevYaw[i]) * alpha;
        }
        const glm::dvec2 dp = pos - player;
        if (!overview && glm::dot(dp, dp) > d2) continue;
        const double ground = road.height(pos);
        const glm::vec3 center(static_cast<float>(pos.x), static_cast<float>(ground) + m_halfH[i], static_cast<float>(pos.y));
        if (!overview && !fr.sphereVisible(center, m_radius[i])) continue;
        ++visible;
        const glm::mat4 M = itemFrame(pos, ground, yaw);
        for (int k = m_first[i]; k < m_first[i] + m_count[i]; ++k) {
            const Part& p = m_parts[static_cast<size_t>(k)];
            m_frame[static_cast<int>(p.prim)].push_back({M * p.local, p.color});
        }
    }
    for (size_t s = 0; s < m_stallSphere.size(); ++s) {
        const glm::vec4& sp = m_stallSphere[s];
        const glm::dvec2 dp = glm::dvec2(sp.x, sp.z) - player;
        if (!overview && glm::dot(dp, dp) > d2) continue;
        if (!overview && !fr.sphereVisible(glm::vec3(sp), sp.w)) continue;
        ++visible;
        for (int k = m_stallFirst[s]; k < m_stallFirst[s] + m_stallCount[s]; ++k) {
            const StaticInst& si = m_stallInst[static_cast<size_t>(k)];
            m_frame[static_cast<int>(si.prim)].push_back(si.d);
        }
    }
    if (overview) m_frame[0].insert(m_frame[0].end(), m_markers.begin(), m_markers.end());
    m_lastVisible = visible;
    m_lastInstances = static_cast<int>(m_frame[0].size() + m_frame[1].size() + m_frame[2].size());
    for (int k = 0; k < 3; ++k) {
        m_mesh[k].setInstances(m_frame[k]);
        m_mesh[k].draw();
    }
    (void)sh;
}

void ClutterMetrics::registerCols(core::Metrics& m) {
    count = m.column("clutter.count");          // 会动的杂物件数（不含路边摊）
    awake = m.column("clutter.awake");          // 醒着（在动）的件数
    moved = m.column("clutter.moved");          // 离开原位超过 0.5 m 的件数
    hits = m.column("clutter.hits");            // 玩家「刚碰上」杂物的累计次数
    hash = m.column("clutter.hash");            // 全体杂物位置和朝向的哈希（低 32 位；确定性检查用）
    hit = m.column("ride.clutter_hit");         // 这一步和杂物：0 无，1 轻碰，2 撞车
    hitId = m.column("clutter.hit_id");         // 这一步刚撞上的杂物编号（−1 = 没有）
    dv = m.column("clutter.dv");                // 最近一次刚碰上杂物时玩家的 |Δv| m/s
    pen = m.column("clutter.max_pen_cm");       // 杂物嵌进楼、墙、灯杆、摊子的最大深度 cm（应 ≈ 0）
}

void ClutterMetrics::write(core::Metrics& m, const ride::ClutterWorld& w, const ride::Vehicle::State& s) const {
    m.set(count, static_cast<double>(w.bodies().size()));
    m.set(awake, static_cast<double>(w.awakeCount()));
    m.set(moved, static_cast<double>(w.movedCount(0.5)));
    m.set(hits, static_cast<double>(s.clutterHitCount));
    m.set(hash, static_cast<double>(w.hash() & 0xffffffffULL));
    m.set(hit, static_cast<double>(s.clutterHitEvent));
    m.set(hitId, static_cast<double>(s.hitBody));
    m.set(dv, s.clutterDv);
    m.set(pen, w.maxPen() * 100.0);
}

}  // namespace game
