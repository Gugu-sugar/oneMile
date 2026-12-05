#include "game/rider_rig.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

namespace game {
namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;

// ---- 尺寸（车身坐标系，单位 m；原点在后轮着地点，车头朝 −z）----
constexpr float kR = RiderRig::kWheelR;
constexpr glm::vec3 kHip(0.0f, 0.86f, -0.36f);      // 骨盆（两髋的中点），坐在座垫上
constexpr float kHipX = 0.11f;                      // 左右髋关节离中线
constexpr float kThigh = 0.42f, kShin = 0.40f;      // 大腿、小腿长
constexpr glm::vec3 kCrank(0.0f, 0.36f, -0.62f);    // NPC 曲柄中心（五通）
constexpr float kCrankR = 0.15f;                    // 曲柄长 = 踏板圆半径
constexpr float kAnkleAbovePedal = 0.06f;           // 脚踝在踏板上方多高
constexpr glm::vec3 kPlayerAnkle(0.0f, 0.62f, -0.74f);  // 玩家（电瓶车）脚踩在踏板上，脚踝的位置
constexpr float kTorsoLean = -0.35f;                // 躯干前倾（绕 x，负 = 向前）约 20°
constexpr glm::vec3 kHand(0.27f, 1.12f, -1.03f);    // 右手握车把的位置（左手 x 取负）
constexpr float kUpperArm = 0.30f, kForearm = 0.30f;

glm::mat4 box(const glm::vec3& c, const glm::vec3& s) {
    return glm::scale(glm::translate(glm::mat4(1.0f), c), s);
}

// 一根从 a 到 b 的「棍子」：单位立方体的 y 轴对准 a→b，长度 = |b − a|，截面 w × w
glm::mat4 segment(const glm::vec3& a, const glm::vec3& b, float w) {
    const glm::vec3 d = b - a;
    const float len = glm::length(d);
    const glm::vec3 y = d / len;
    const glm::vec3 ref = std::abs(y.x) < 0.9f ? glm::vec3(1, 0, 0) : glm::vec3(0, 0, 1);
    const glm::vec3 z = glm::normalize(glm::cross(ref, y));
    const glm::vec3 x = glm::cross(y, z);
    glm::mat4 m(1.0f);
    m[0] = glm::vec4(x * w, 0.0f);
    m[1] = glm::vec4(y * len, 0.0f);
    m[2] = glm::vec4(z * w, 0.0f);
    m[3] = glm::vec4((a + b) * 0.5f, 1.0f);
    return m;
}

// 三维两段式：肩 s、手 h、上臂 l1、前臂 l2，肘往 hint 方向弯。够不着时伸直
glm::vec3 elbow(const glm::vec3& s, const glm::vec3& h, float l1, float l2, const glm::vec3& hint) {
    const glm::vec3 d = h - s;
    const float r = std::min(glm::length(d), l1 + l2 - 1e-4f);
    const glm::vec3 n = glm::normalize(d);
    const float along = (l1 * l1 - l2 * l2 + r * r) / (2.0f * r);
    const float up = std::sqrt(std::max(0.0f, l1 * l1 - along * along));
    const glm::vec3 perp = glm::normalize(hint - glm::dot(hint, n) * n);
    return s + n * along + perp * up;
}

}  // namespace

void RiderRig::solveLeg(float dy, float dz, float l1, float l2, float& a, float& k) {
    // 髋关节 H 在原点，目标 T = (dy, dz)（y-z 平面）。三角形 H—膝—T 三边 l1、l2、r，余弦定理求两个角：
    //   β = 大腿和 H→T 连线的夹角，γ = 膝盖处的内角
    // 大腿方向 = Rx(a)·(0,−1,0) = (0, −cos a, −sin a)：a 增大，大腿往前（−z）抬
    float r = std::sqrt(dy * dy + dz * dz);
    r = std::clamp(r, std::abs(l1 - l2) + 1e-4f, l1 + l2 - 1e-4f);
    const float phi = std::atan2(-dz, -dy);  // H→T 的方向角（同样的约定：0 = 竖直向下）
    const float beta = std::acos(std::clamp((l1 * l1 + r * r - l2 * l2) / (2.0f * l1 * r), -1.0f, 1.0f));
    const float gamma = std::acos(std::clamp((l1 * l1 + l2 * l2 - r * r) / (2.0f * l1 * l2), -1.0f, 1.0f));
    a = phi + beta;      // 膝盖朝前：大腿比连线再往前转 β
    k = -(kPi - gamma);  // 小腿相对大腿往后折（伸直时 γ = π，k = 0）
}

RiderRig::RiderRig() {
    using gfx::hier::Channel;
    using gfx::hier::Key;
    using gfx::hier::Track;

    // ---- 节点（父节点在前）----
    m_bike = m_rig.add("bike", -1, glm::vec3(0.0f));
    m_rearWheel = m_rig.add("rear_wheel", m_bike, glm::vec3(0.0f, kR, 0.0f));
    const int fork = m_rig.add("fork", m_bike, glm::vec3(0.0f, 0.78f, -1.08f));
    m_frontWheel = m_rig.add("front_wheel", fork, glm::vec3(0.0f, kR - 0.78f, -0.12f));  // 世界里在 (0, R, −1.2)
    m_crank = m_rig.add("crank", m_bike, kCrank);
    m_pelvis = m_rig.add("pelvis", m_bike, kHip);
    m_torso = m_rig.add("torso", m_pelvis, glm::vec3(0.0f, 0.04f, 0.0f));
    m_head = m_rig.add("head", m_torso, glm::vec3(0.0f, 0.58f, 0.0f));
    const char* side[2] = {"L", "R"};
    for (int i = 0; i < 2; ++i) {
        const float sx = i == 0 ? -kHipX : kHipX;
        m_thigh[i] = m_rig.add(std::string("thigh_") + side[i], m_pelvis, glm::vec3(sx, 0.0f, 0.0f));
        m_shin[i] = m_rig.add(std::string("shin_") + side[i], m_thigh[i], glm::vec3(0.0f, -kThigh, 0.0f));
        m_foot[i] = m_rig.add(std::string("foot_") + side[i], m_shin[i], glm::vec3(0.0f, -kShin, 0.0f));
    }

    // ---- 静止姿势：躯干前倾，头反着转回来保持竖直（子节点继承父节点的转动，所以要抵消）----
    m_rest.assign(static_cast<size_t>(m_rig.size()), glm::vec3(0.0f));
    m_rest[static_cast<size_t>(m_torso)].x = kTorsoLean;
    m_rest[static_cast<size_t>(m_head)].x = -kTorsoLean;

    // ---- 零件 ----
    auto add = [&](int node, RigMesh mesh, const glm::mat4& local, int color, unsigned mask = 3) {
        m_parts.push_back(RigPart{node, mesh, local, color, mask});
    };
    // 车轮：圆柱 + 两根交叉的辐条（比轮胎宽一点，从侧面露出来，车轮转起来才看得出）
    for (int w : {m_rearWheel, m_frontWheel}) {
        add(w, RigMesh::Cyl, box(glm::vec3(0.0f), glm::vec3(0.09f, 2 * kR, 2 * kR)), kColWheel);
        add(w, RigMesh::Cube, box(glm::vec3(0.0f), glm::vec3(0.10f, 1.7f * kR, 0.035f)), kColFrame);
        add(w, RigMesh::Cube, box(glm::vec3(0.0f), glm::vec3(0.10f, 0.035f, 1.7f * kR)), kColFrame);
    }
    // 车头：立管 + 车把（挂在 fork 上）
    add(fork, RigMesh::Cube, box(glm::vec3(0.0f), glm::vec3(0.12f, 0.70f, 0.12f)), kColFrame);
    add(fork, RigMesh::Cube, box(glm::vec3(0.0f, 0.36f, 0.03f), glm::vec3(0.62f, 0.05f, 0.05f)), kColDark);
    // 车身：玩家是带脚踏板的电瓶车（宽踏板），NPC 是细车架 + 座管 + 曲柄
    add(m_bike, RigMesh::Cube, box({0.0f, 0.45f, -0.6f}, {0.30f, 0.22f, 1.25f}), kColFrame, kPlayer);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.40f, -0.62f}, {0.12f, 0.14f, 1.10f}), kColFrame, kNpc);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.57f, -0.40f}, {0.08f, 0.30f, 0.08f}), kColFrame, kNpc);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.74f, -0.38f}, {0.28f, 0.12f, 0.58f}), kColDark);   // 座垫
    add(m_bike, RigMesh::Cube, box({0.0f, 0.72f, 0.12f}, {0.30f, 0.05f, 0.50f}), kColDark);    // 后货架
    add(m_bike, RigMesh::Cube, box({0.0f, 1.02f, 0.20f}, {0.44f, 0.42f, 0.42f}), kColBox, kNpc);  // 外卖箱（玩家的箱子另画）
    add(m_crank, RigMesh::Cube, box({0.0f, 0.0f, 0.0f}, {0.26f, 0.07f, 0.07f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({-0.13f, 0.5f * kCrankR, 0.0f}, {0.03f, kCrankR, 0.03f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({0.13f, -0.5f * kCrankR, 0.0f}, {0.03f, kCrankR, 0.03f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({-0.16f, kCrankR, 0.0f}, {0.08f, 0.02f, 0.07f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({0.16f, -kCrankR, 0.0f}, {0.08f, 0.02f, 0.07f}), kColDark, kNpc);
    // 人：骨盆、躯干、头盔 + 脸
    add(m_pelvis, RigMesh::Cube, box({0.0f, 0.0f, 0.02f}, {0.30f, 0.14f, 0.26f}), kColPants);
    add(m_torso, RigMesh::Cube, box({0.0f, 0.28f, 0.0f}, {0.38f, 0.56f, 0.24f}), kColJacket);
    add(m_head, RigMesh::Cube, box({0.0f, 0.13f, 0.01f}, {0.25f, 0.24f, 0.27f}), kColHelmet);
    add(m_head, RigMesh::Cube, box({0.0f, 0.10f, -0.07f}, {0.19f, 0.13f, 0.15f}), kColSkin);
    // 腿：大腿、小腿是从关节往下的方块，脚（鞋）往前伸
    for (int i = 0; i < 2; ++i) {
        add(m_thigh[i], RigMesh::Cube, box({0.0f, -0.5f * kThigh, 0.0f}, {0.13f, kThigh + 0.04f, 0.14f}), kColPants);
        add(m_shin[i], RigMesh::Cube, box({0.0f, -0.5f * kShin, 0.0f}, {0.10f, kShin, 0.11f}), kColPants);
        add(m_foot[i], RigMesh::Cube, box({0.0f, -0.03f, -0.06f}, {0.10f, 0.07f, 0.22f}), kColDark);
    }
    // 手臂：肩在躯干上，手在车把上，肘往外、往后弯。躯干不动，所以算一次、挂在躯干上就行
    std::vector<glm::mat4> rest;
    m_rig.world(glm::mat4(1.0f), m_rest, rest);
    const glm::mat4 toTorso = glm::inverse(rest[static_cast<size_t>(m_torso)]);
    for (int i = 0; i < 2; ++i) {
        const float sx = i == 0 ? -1.0f : 1.0f;
        const glm::vec3 shoulder(0.21f * sx, 0.50f, 0.0f);  // 躯干坐标系
        const glm::vec3 hand = glm::vec3(toTorso * glm::vec4(kHand.x * sx, kHand.y, kHand.z, 1.0f));
        const glm::vec3 e = elbow(shoulder, hand, kUpperArm, kForearm, glm::vec3(0.6f * sx, -1.0f, 0.5f));
        add(m_torso, RigMesh::Cube, segment(shoulder, e, 0.10f), kColJacket);
        add(m_torso, RigMesh::Cube, segment(e, hand, 0.08f), kColJacket);
        add(m_torso, RigMesh::Cube, box(hand, glm::vec3(0.08f)), kColSkin);
    }

    // ---- 中档（kMid，7 个零件）：车轮换 6 边形、没有辐条；车架 + 座垫 + 货架并成一块；腿并成一块挂在车身上
    //      （不蹬车）；没有手臂、曲柄、脸。远处看轮廓和颜色差不多，三角形少很多 ----
    for (int w : {m_rearWheel, m_frontWheel})
        add(w, RigMesh::Cyl6, box(glm::vec3(0.0f), glm::vec3(0.09f, 2 * kR, 2 * kR)), kColWheel, kMid);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.55f, -0.50f}, {0.20f, 0.40f, 1.20f}), kColDark, kMid);   // 车架 + 座垫 + 货架
    add(m_bike, RigMesh::Cube, box({0.0f, 1.02f, 0.20f}, {0.44f, 0.42f, 0.42f}), kColBox, kMid);     // 外卖箱
    add(m_bike, RigMesh::Cube, box({0.0f, 0.62f, -0.52f}, {0.30f, 0.46f, 0.34f}), kColPants, kMid);  // 两条腿
    add(m_torso, RigMesh::Cube, box({0.0f, 0.28f, -0.04f}, {0.44f, 0.58f, 0.30f}), kColJacket, kMid);  // 躯干（含手臂的宽度）
    add(m_head, RigMesh::Cube, box({0.0f, 0.13f, 0.01f}, {0.25f, 0.24f, 0.27f}), kColHelmet, kMid);
    // ---- 远档（kFar，2 个盒子）：车（连外卖箱）一块、人一块，按静止姿势的外形量出来 ----
    add(m_bike, RigMesh::Cube, box({0.0f, 0.62f, -0.53f}, {0.36f, 1.24f, 1.88f}), kColDark, kFar);
    add(m_bike, RigMesh::Cube, box({0.0f, 1.28f, -0.50f}, {0.40f, 0.90f, 0.44f}), kColJacket, kFar);

    // ---- 蹬车片段：每 45° 一个关键帧，用 IK 解出脚踝落在踏板圆上时的三个角 ----
    std::vector<Key> thigh, shin, foot;
    for (int j = 0; j < 8; ++j) {
        const float deg = 45.0f * static_cast<float>(j);
        const glm::vec3 t = pedalTarget(deg, -1) - (kHip + glm::vec3(-kHipX, 0.0f, 0.0f));
        float a = 0, k = 0;
        solveLeg(t.y, t.z, kThigh, kShin, a, k);
        thigh.push_back({deg, a});
        shin.push_back({deg, k});
        foot.push_back({deg, -(a + k)});  // 脚掌和车身保持平行
    }
    m_pedal.tracks = {Track(thigh, true, 360.0f), Track(shin, true, 360.0f), Track(foot, true, 360.0f)};
    for (int i = 0; i < 2; ++i) {
        const float ph = i == 0 ? 0.0f : 180.0f;  // 右腿差半圈
        m_pedal.channels.push_back(Channel{m_thigh[i], 0, 0, ph});
        m_pedal.channels.push_back(Channel{m_shin[i], 0, 1, ph});
        m_pedal.channels.push_back(Channel{m_foot[i], 0, 2, ph});
    }

    // ---- 扭头片段：进度 0..1，左看约 50°、右看约 50°、回正 ----
    m_scan = Track({{0.0f, 0.0f}, {0.3f, 0.9f}, {0.65f, -0.9f}, {1.0f, 0.0f}});

    // ---- 玩家踩踏板的姿势 ----
    const glm::vec3 pa = kPlayerAnkle - kHip;
    solveLeg(pa.y, pa.z, kThigh, kShin, m_seatA, m_seatK);
}

glm::vec3 RiderRig::pedalTarget(float pedalDeg, int side) const {
    // 踏板圆：θ = 0 在最上面，往前转（顶上的踏板往 −z 走）：P = C + r·(0, cos θ, −sin θ)
    const float th = (pedalDeg + (side > 0 ? 180.0f : 0.0f)) * kDeg;
    return kCrank + glm::vec3(side > 0 ? kHipX : -kHipX, kCrankR * std::cos(th) + kAnkleAbovePedal,
                              -kCrankR * std::sin(th));
}

glm::vec3 RiderRig::ankle(const std::vector<glm::vec3>& euler, int side) const {
    m_rig.world(glm::mat4(1.0f), euler, m_world);
    return glm::vec3(m_world[static_cast<size_t>(m_foot[side > 0 ? 1 : 0])][3]);
}

void RiderRig::poseStatic(float wheelRad, std::vector<glm::vec3>& euler) const {
    euler = m_rest;
    euler[static_cast<size_t>(m_rearWheel)].x = wheelRad;
    euler[static_cast<size_t>(m_frontWheel)].x = wheelRad;
}

void RiderRig::poseNpc(float pedalDeg, float wheelRad, float headYaw, std::vector<glm::vec3>& euler) const {
    euler = m_rest;
    m_pedal.apply(pedalDeg, euler);
    // 曲柄跟着踏板转：Rx(−θ)·(0, 1, 0) = (0, cos θ, −sin θ)，和 pedalTarget 的踏板圆一致
    euler[static_cast<size_t>(m_crank)].x = -pedalDeg * kDeg;
    euler[static_cast<size_t>(m_rearWheel)].x = wheelRad;
    euler[static_cast<size_t>(m_frontWheel)].x = wheelRad;
    euler[static_cast<size_t>(m_head)].y += headYaw;
}

void RiderRig::posePlayer(float wheelRad, float footWeight, int footSide, const glm::vec3& legDir,
                          std::vector<glm::vec3>& euler) const {
    euler = m_rest;
    euler[static_cast<size_t>(m_rearWheel)].x = wheelRad;
    euler[static_cast<size_t>(m_frontWheel)].x = wheelRad;
    for (int i = 0; i < 2; ++i) {
        euler[static_cast<size_t>(m_thigh[i])].x = m_seatA;
        euler[static_cast<size_t>(m_shin[i])].x = m_seatK;
        euler[static_cast<size_t>(m_foot[i])].x = -(m_seatA + m_seatK);
    }
    if (footWeight <= 0.0f) return;
    // 伸出去的姿势：整条腿伸直、沿 legDir。大腿方向 = Rz(c)·Rx(a)·(0,−1,0) = (cos a·sin c, −cos a·cos c, −sin a)
    const float a = std::asin(std::clamp(-legDir.z, -1.0f, 1.0f));
    const float c = std::atan2(legDir.x, -legDir.y);
    const size_t i = footSide > 0 ? 1 : 0;
    const float w = std::clamp(footWeight, 0.0f, 1.0f);
    auto mix = [w](float x, float y) { return x + (y - x) * w; };
    euler[static_cast<size_t>(m_thigh[i])].x = mix(m_seatA, a);
    euler[static_cast<size_t>(m_thigh[i])].z = mix(0.0f, c);
    euler[static_cast<size_t>(m_shin[i])].x = mix(m_seatK, 0.0f);
    euler[static_cast<size_t>(m_foot[i])].x = mix(-(m_seatA + m_seatK), -a);
}

float RiderRig::footWeight(float elapsed, float total) {
    // 关键帧（线性，不超调）：0 → 0.2 s 伸出，保持，最后 0.3 s 收回；撑地太短时按比例压缩
    const float out = std::min(0.2f, total * 0.4f), back = std::min(0.3f, total * 0.5f);
    const gfx::hier::Track tr({{0.0f, 0.0f}, {out, 1.0f}, {std::max(out, total - back), 1.0f}, {total, 0.0f}}, false,
                              0.0f, true);
    const float w = tr.sample(elapsed);
    return w * w * (3.0f - 2.0f * w);  // 再过一道 smoothstep：起止的速度为 0，不会「啪」一下弹出去
}

glm::vec3 RiderRig::legDirection(const glm::mat3& bodyRot, int side, float outDeg) {
    // 车身侧向（side 那一边）压平到水平面，作为「往外」的方向
    glm::vec3 out = bodyRot * glm::vec3(side > 0 ? 1.0f : -1.0f, 0.0f, 0.0f);
    out.y = 0.0f;
    out = glm::length(out) > 1e-4f ? glm::normalize(out) : glm::vec3(side > 0 ? 1.0f : -1.0f, 0.0f, 0.0f);
    const float o = outDeg * kDeg;
    const glm::vec3 world = glm::vec3(0.0f, -std::cos(o), 0.0f) + out * std::sin(o);
    return glm::transpose(bodyRot) * world;  // 世界 → 车身（旋转矩阵的逆 = 转置）
}

void cylinderData(int n, std::vector<gfx::Vertex>& v, std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    auto ring = [n](int k) {
        const float t = 2.0f * kPi * static_cast<float>(k) / static_cast<float>(n);
        return glm::vec2(0.5f * std::cos(t), 0.5f * std::sin(t));  // (y, z)
    };
    for (int k = 0; k < n; ++k) {
        // 侧面：每一条四个顶点，法线取这一条的中间方向（平直着色，看得出棱）
        const glm::vec2 a = ring(k), b = ring(k + 1);
        const glm::vec2 m = glm::normalize(a + b);
        const glm::vec3 nrm(0.0f, m.x, m.y);
        const auto base = static_cast<uint32_t>(v.size());
        v.push_back({{-0.5f, a.x, a.y}, nrm});
        v.push_back({{0.5f, a.x, a.y}, nrm});
        v.push_back({{0.5f, b.x, b.y}, nrm});
        v.push_back({{-0.5f, b.x, b.y}, nrm});
        idx.insert(idx.end(), {base, base + 2, base + 1, base, base + 3, base + 2});  // 逆时针（从外面看）
    }
    for (int s = -1; s <= 1; s += 2) {  // 两个端面：扇形
        const glm::vec3 nrm(static_cast<float>(s), 0.0f, 0.0f);
        const auto c = static_cast<uint32_t>(v.size());
        v.push_back({{0.5f * s, 0.0f, 0.0f}, nrm});
        for (int k = 0; k < n; ++k) {
            const glm::vec2 a = ring(k);
            v.push_back({{0.5f * s, a.x, a.y}, nrm});
        }
        for (int k = 0; k < n; ++k) {
            const uint32_t p = c + 1 + static_cast<uint32_t>(k), q = c + 1 + static_cast<uint32_t>((k + 1) % n);
            if (s > 0) idx.insert(idx.end(), {c, p, q});
            else idx.insert(idx.end(), {c, q, p});
        }
    }
}

}  // namespace game
