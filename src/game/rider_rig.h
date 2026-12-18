#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "gfx/hier.h"
#include "gfx/mesh.h"

namespace game {

// T018：骑手 + 电瓶车的零件树和三段动画（NPC 和玩家共用一棵树，纯计算，可单元测试）。
//
// 坐标系 = 车身坐标系（CLAUDE.md）：x 右、y 上、z 后，原点在后轮着地点（和 Vehicle::State::pos 一致），
// 前轮在 z = −1.2。零件树（括号里是父节点）：
//     bike ─┬─ rear_wheel                      车轮：按骑过的距离转（转角 = 距离 / 半径）
//           ├─ fork ── front_wheel
//           ├─ crank                           曲柄（NPC）：按踏板转角转
//           └─ pelvis ─┬─ torso ─── head       头：扭头（偏航）
//                      ├─ thigh_L ── shin_L ── foot_L
//                      └─ thigh_R ── shin_R ── foot_R
// 手臂和车把是挂在 torso / fork 上的零件（不动，跟着父节点走）。
//
// 三段动画：
//   · 蹬车（NPC）：横轴是踏板转角 θ（度），不是时间；θ = 骑过的距离 / swarm.pedal_m × 360°，所以和帧率无关。
//     8 个关键帧（每 45°）上的大腿、小腿、脚的角度，是建树时用两段式 IK 解出来的（脚踝落在踏板圆上）；
//     关键帧之间用 Catmull-Rom 插值。右腿用同一组轨道、相位差 180°。
//   · 扭头（NPC）：「左看 → 右看 → 回正」，横轴是进度 0..1（由到冲突点的距离折算，见 swarm_fx）。
//   · 撑地伸腿（玩家）：一条「伸出 → 保持 → 收回」的权重轨道（时间轴），把一侧的腿从踩踏板的姿势
//     混合到「在世界里接近竖直、略向外撑」的姿势。
//
// LOD（阶段 ③）：同一棵树上挂三套 NPC 零件，用 mask 选：
//   · kNpc  近档：全部零件（43 个，车轮 12 边形圆柱 + 辐条、曲柄、手臂），全部动画；
//   · kMid  中档：7 个零件（两个 6 边形车轮、车架、外卖箱、躯干、头盔、腿并成的一块），只转车轮；
//   · kFar  远档：2 个盒子（人、车），不动。
// 从 Head 起是玩家专用网格，顶点直接用关节局部坐标（米）。
enum class RigMesh : int { Cube, Cyl, Cyl6, Rounded, Head, Jacket, Hip, Thigh, Shin, Shoe, Sleeve, Forearm, Glove, Count };

enum RigColor : int { kColFrame = 0, kColDark, kColWheel, kColJacket, kColPants, kColSkin, kColHelmet, kColBox, kColTail, kColTread, kColTape, kColPanel, kColCount };

struct RigPart {
    int node = 0;
    RigMesh mesh = RigMesh::Cube;
    glm::mat4 local{1.0f};  // 零件相对节点的矩阵（单位立方体 / 单位圆柱 → 这块零件）
    int color = kColFrame;
    unsigned mask = 3;      // 1 = NPC 近档，2 = 玩家，4 = NPC 中档，8 = NPC 远档
};

class RiderRig {
public:
    static constexpr unsigned kNpc = 1, kPlayer = 2, kMid = 4, kFar = 8, kSettle = 16;
    static constexpr float kWheelR = 0.26f;  // 车轮半径 m
    static constexpr float kRackTop = 0.745f;  // 后货架上表面，车身局部坐标（m）

    RiderRig();

    const gfx::hier::Rig& rig() const { return m_rig; }
    const std::vector<RigPart>& parts() const { return m_parts; }
    const gfx::hier::Clip& pedalClip() const { return m_pedal; }
    int nodeCount() const { return m_rig.size(); }

    // 中档、远档：静止姿势 + 车轮转角（中档转车轮，远档传 0）
    void poseStatic(float wheelRad, std::vector<glm::vec3>& euler) const;
    // NPC：踏板转角（度）、车轮转角（弧度，按骑过的距离 / 半径，向前滚为负）、头的偏航（弧度，正 = 向左看）
    void poseNpc(float pedalDeg, float wheelRad, float headYaw, std::vector<glm::vec3>& euler) const;
    // 玩家：脚踩踏板不蹬。footWeight ∈ [0,1] 是伸腿的权重（0 = 踩着踏板，1 = 完全伸出），footSide −1 = 左腿、+1 = 右腿，
    // legDir = 伸出去的腿在车身坐标系里的方向（单位向量，由 legDirection 算）
    void posePlayer(float wheelRad, float footWeight, int footSide, const glm::vec3& legDir,
                    std::vector<glm::vec3>& euler) const;

    // T027 下车开箱动画。progress ∈ [0,1]：
    //   0.00–0.16 左脚撑地、松开把手
    //   0.16–0.38 右腿跨过车座、站到车身左侧地面
    //   0.38–0.65 走两步到车尾外卖箱旁并转身面向箱子
    //   0.65–1.00 抬起双臂掀开箱盖（lidAngle_out 从 0 → 1）
    // pelvisOffset_out：骨盆相对车座的平移（车身坐标系），让骑手真正下车并走到车尾
    void poseSettle(float progress, std::vector<glm::vec3>& euler, glm::vec3& pelvisOffset_out,
                    float& lidAngle_out) const;

    // 把零件交给 f(mesh, model, color)。root = 车身矩阵（世界 ← 车身），mask 选 NPC 或玩家
    template <class F>
    void emit(const glm::mat4& root, const std::vector<glm::vec3>& euler, unsigned mask, F&& f) const {
        m_rig.world(root, euler, m_world);
        for (const RigPart& p : m_parts)
            if (p.mask & mask) f(p.mesh, m_world[static_cast<size_t>(p.node)] * p.local, p.color);
    }

    // 箱内观察窗只需要车架、车座和车轮，头和躯干会遮挡观察镜头。
    template <class F>
    void emitBike(const glm::mat4& root, const std::vector<glm::vec3>& euler, F&& f) const {
        m_rig.world(root, euler, m_world);
        for (const auto& p : m_parts)
            if ((p.mask & kPlayer) && !isRiderNode(p.node)) f(p.mesh, m_world[p.node] * p.local, p.color);
    }

    struct Contact {
        glm::vec3 hand[2]{};  // 车身坐标，左手扶箱，右手握盖
        float weight = 0.f;
    };
    // 必须在 emitSettle 后读取，此时已包含下车平移和头部前倾。
    glm::vec3 eyePosition() const {
        return glm::vec3(m_worldRider[m_head] * glm::vec4(0, .13f, -.125f, 1));
    }

    // T027 结算动画专用发射：车辆零件留在车身原位，骑手（pelvis 及其全部子孙节点）叠加 pelvisOffset 平移
    template <class F>
    void emitSettle(const glm::mat4& root, const std::vector<glm::vec3>& euler, const glm::vec3& pelvisOffset,
                    F&& f, const Contact* contact = nullptr) const {
        m_rig.world(root, euler, m_world);
        const glm::mat4 riderRoot = root * glm::translate(glm::mat4(1.0f), pelvisOffset);
        m_rig.world(riderRoot, euler, m_worldRider);
        if (contact && contact->weight > 0.f) reach(root, *contact);
        for (const RigPart& p : m_parts) {
            if (!(p.mask & kSettle)) continue;
            const bool isRider = isRiderNode(p.node);
            const glm::mat4& w = isRider ? m_worldRider[static_cast<size_t>(p.node)]
                                         : m_world[static_cast<size_t>(p.node)];
            f(p.mesh, w * p.local, p.color);
        }
    }

    // 结算姿势下左/右脚踝（或鞋底）在车身坐标系里的位置（单元测试验证脚不穿地用）
    glm::vec3 settleAnkle(const std::vector<glm::vec3>& euler, const glm::vec3& pelvisOffset, int side) const;
    bool isRiderNode(int node) const;

    // ---- 单元测试和调试用 ----
    // 踏板上脚踝该在的位置（车身坐标系）；side −1 = 左、+1 = 右（右脚踏板差 180°）
    glm::vec3 pedalTarget(float pedalDeg, int side) const;
    // 正向运动学：这组角度下脚踝（foot 节点原点）在车身坐标系里的位置
    glm::vec3 ankle(const std::vector<glm::vec3>& euler, int side) const;
    // 伸腿的权重轨道：elapsed = 撑地开始后过了多久，total = ride.foot_time
    static float footWeight(float elapsed, float total);
    // 扭头片段：进度 0..1 → 偏航（弧度）
    float scanYaw(float progress) const { return m_scan.sample(progress); }

    // 撑地时伸出去的腿的方向（车身坐标系）：世界竖直向下、往外偏 outDeg 度，再换到车身坐标系。
    // bodyRot = 车身的朝向（世界 ← 车身，Vehicle::orientationOf），side −1 = 左
    static glm::vec3 legDirection(const glm::mat3& bodyRot, int side, float outDeg);

    // 两段式 IK（平面，y-z 平面内）：从髋关节到目标 (dy, dz)，大腿长 l1、小腿长 l2，膝盖朝前（−z）。
    // 输出大腿俯仰角 a 和膝盖相对大腿的转角 k（都绕 x）。够不着时把腿伸直指向目标
    static void solveLeg(float dy, float dz, float l1, float l2, float& a, float& k);

private:
    void reach(const glm::mat4& root, const Contact& contact) const;
    gfx::hier::Rig m_rig;
    std::vector<RigPart> m_parts;
    std::vector<glm::vec3> m_rest;  // 静止姿势（躯干前倾、头扶正、手臂）
    gfx::hier::Clip m_pedal;        // 蹬车
    gfx::hier::Track m_scan;        // 扭头
    float m_seatA = 0, m_seatK = 0;  // 玩家踩踏板的大腿、膝盖角
    int m_bike = 0, m_rearWheel = 0, m_frontWheel = 0, m_crank = 0, m_pelvis = 0, m_torso = 0, m_head = 0;
    int m_thigh[2] = {0, 0}, m_shin[2] = {0, 0}, m_foot[2] = {0, 0};  // [0] = 左、[1] = 右
    int m_arm[2] = {0, 0}, m_forearm[2] = {0, 0};                      // T027：结算可动手臂 [0] = 左、[1] = 右
    mutable std::vector<glm::mat4> m_world;       // emit 的临时缓冲
    mutable std::vector<glm::mat4> m_worldRider;  // T027：emitSettle 的骑手世界矩阵缓冲
};

// 低多边形圆柱：轴沿 x，半径 0.5、长 1（和单位立方体同一种缩放约定），segments 条侧面，每面平直法线（棱角分明）
void cylinderData(int segments, std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx);

}  // namespace game
