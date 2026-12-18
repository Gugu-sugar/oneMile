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
    // 目标与肘部引导方向平行时，选一根与手臂不平行的轴。
    auto side = hint - glm::dot(hint, n) * n;
    if (glm::dot(side, side) < 1e-8f)
        side = glm::cross(n, std::abs(n.y) < .9f ? glm::vec3(0,1,0) : glm::vec3(1,0,0));
    const glm::vec3 perp = glm::normalize(side);
    return s + n * along + perp * up;
}

}  // namespace

// 保持两段骨长不变。腕点和肘的弯曲方向都随车身变换，避免转弯后手仍指着世界坐标。
void RiderRig::reach(const glm::mat4& root, const Contact& c) const {
    const glm::mat3 axes(root);
    for (int i = 0; i < 2; ++i) {
        auto& arm = m_worldRider[m_arm[i]];
        auto& fore = m_worldRider[m_forearm[i]];
        const glm::vec3 shoulder(arm[3]);
        const glm::vec3 wrist(fore * glm::vec4(0, -kForearm, 0, 1));
        const glm::vec3 goal(root * glm::vec4(c.hand[i], 1));
        const glm::vec3 d = glm::mix(wrist, goal, c.weight) - shoulder;
        const float r = glm::length(d);
        if (r < 1e-5f) continue;
        const auto hand = shoulder + d * std::min(1.f, (kUpperArm + kForearm - 1e-4f) / r);
        const auto out = axes * glm::vec3(-1.f, -.55f, i ? .85f : -.85f);
        const auto joint = elbow(shoulder, hand, kUpperArm, kForearm, out);
        auto orient = [&](glm::vec3 a, glm::vec3 b) {
            const auto y = glm::normalize(a - b);
            auto z = glm::cross(axes[0], y);
            if (glm::dot(z,z) < 1e-6f) z = glm::cross(axes[2], y);
            z = glm::normalize(z);
            return glm::mat4(glm::vec4(glm::cross(y,z),0), glm::vec4(y,0), glm::vec4(z,0), glm::vec4(a,1));
        };
        arm = orient(shoulder, joint);
        fore = orient(joint, hand);
    }
}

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
    // T027：可动手臂节点（结算下车走路、抬手掀盖用；只挂 kSettle 零件，不影响 NPC 和玩家骑行）
    for (int i = 0; i < 2; ++i) {
        const float sx = i == 0 ? -0.21f : 0.21f;
        m_arm[i] = m_rig.add(std::string("arm_") + side[i], m_torso, glm::vec3(sx, 0.50f, 0.0f));
        m_forearm[i] = m_rig.add(std::string("forearm_") + side[i], m_arm[i], glm::vec3(0.0f, -kUpperArm, 0.0f));
    }

    // ---- 静止姿势：躯干前倾，头反着转回来保持竖直（子节点继承父节点的转动，所以要抵消）----
    m_rest.assign(static_cast<size_t>(m_rig.size()), glm::vec3(0.0f));
    m_rest[static_cast<size_t>(m_torso)].x = kTorsoLean;
    m_rest[static_cast<size_t>(m_head)].x = -kTorsoLean;

    // ---- 零件 ----
    // 默认 mask 包含 kNpc | kPlayer | kSettle（骑手和电瓶车共用件）；手握车把的静态手臂不含 kSettle，结算改用可动手臂
    auto add = [&](int node, RigMesh mesh, const glm::mat4& local, int color, unsigned mask = kNpc | kPlayer | kSettle) {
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
    add(m_bike, RigMesh::Cube, box({0.0f, 0.45f, -0.6f}, {0.30f, 0.22f, 1.25f}), kColFrame, kPlayer | kSettle);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.40f, -0.62f}, {0.12f, 0.14f, 1.10f}), kColFrame, kNpc);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.57f, -0.40f}, {0.08f, 0.30f, 0.08f}), kColFrame, kNpc);
    add(m_bike, RigMesh::Cube, box({0.0f, 0.74f, -0.38f}, {0.28f, 0.12f, 0.58f}), kColDark);   // 座垫
    add(m_bike, RigMesh::Cube, box({0.0f, kRackTop - 0.025f, 0.12f}, {0.30f, 0.05f, 0.50f}), kColDark);    // 后货架
    // 车尾灯与支架固定在货架下沿，胎纹跟随后轮节点旋转，半径不超出原接地圆。
    const unsigned player = kPlayer | kSettle;
    add(m_bike, RigMesh::Cube, box({0, .658f, .306f}, {.21f,.082f,.098f}), kColDark, player);
    add(m_bike, RigMesh::Cube, box({0, .666f, .359f}, {.156f,.050f,.018f}), kColTail, player);
    for (float sign : {-1.f, 1.f}) {
        add(m_bike, RigMesh::Cube, box({sign*.108f,.662f,.346f}, {.036f,.035f,.028f}), kColBox, player);
        add(m_bike, RigMesh::Cube, segment({sign*.072f,.26f,0}, {sign*.10f,.697f,.255f}, .027f), kColDark, player);
    }
    // 轮胎是 12 边柱，在每个平面布两组人字纹，和胎面一起转动。
    for (int i = 0; i < 12; ++i) {
        const auto face = glm::rotate(glm::mat4(1), (i+.5f)*kPi/6.f, glm::vec3(1,0,0));
        for (float sign : {-1.f, 1.f}) for (float z : {-.031f, .031f}) {
            auto pose = glm::translate(face, {sign*.019f, kR*std::cos(kPi/12.f), z});
            pose = glm::rotate(pose, sign*.45f, glm::vec3(0,1,0));
            add(m_rearWheel, RigMesh::Cube, glm::scale(pose, {.039f,.003f,.012f}), kColTread, player);
        }
    }
    add(m_bike, RigMesh::Cube, box({0.0f, 1.02f, 0.20f}, {0.44f, 0.42f, 0.42f}), kColBox, kNpc);  // 外卖箱（玩家的箱子另画）
    add(m_crank, RigMesh::Cube, box({0.0f, 0.0f, 0.0f}, {0.26f, 0.07f, 0.07f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({-0.13f, 0.5f * kCrankR, 0.0f}, {0.03f, kCrankR, 0.03f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({0.13f, -0.5f * kCrankR, 0.0f}, {0.03f, kCrankR, 0.03f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({-0.16f, kCrankR, 0.0f}, {0.08f, 0.02f, 0.07f}), kColDark, kNpc);
    add(m_crank, RigMesh::Cube, box({0.16f, -kCrankR, 0.0f}, {0.08f, 0.02f, 0.07f}), kColDark, kNpc);
    // NPC 近档的衣身、肩袖和头盔共用一个圆肩体。背箱仍固定在车上。
    auto rounded = [&](int node, glm::vec3 center, glm::vec3 size, int color) {
        add(node,RigMesh::Rounded,box(center,size),color,kNpc);
    };
    add(m_bike,RigMesh::Cube,box({0,1.196f,.20f},{.455f,.036f,.435f}),kColPanel,kNpc);
    add(m_bike,RigMesh::Cube,box({0,1.095f,.20f},{.446f,.033f,.426f}),kColTape,kNpc);
    rounded(m_pelvis,{0,0,.018f},{.344f,.163f,.267f},kColPants);
    rounded(m_torso,{0,.24f,0},{.415f,.52f,.282f},kColJacket);
    rounded(m_torso,{0,.492f,0},{.492f,.192f,.272f},kColPanel);
    rounded(m_torso,{0,.417f,0},{.459f,.042f,.294f},kColTape);
    rounded(m_head,{0,.075f,-.026f},{.193f,.211f,.215f},kColSkin);
    rounded(m_head,{0,.192f,.009f},{.281f,.174f,.315f},kColHelmet);
    rounded(m_head,{0,.146f,.009f},{.286f,.032f,.319f},kColTape);
    rounded(m_head,{0,.148f,-.135f},{.247f,.032f,.151f},kColDark);
    rounded(m_head,{0,.101f,-.112f},{.193f,.062f,.075f},kColDark);
    const glm::mat4 identity(1);
    add(m_pelvis, RigMesh::Hip, identity, kColPants, player);
    add(m_torso, RigMesh::Jacket, identity, kColJacket, player);
    add(m_head, RigMesh::Head, identity, kColSkin, player);
    // 腿：大腿、小腿是从关节往下的方块，脚（鞋）往前伸
    for (int i = 0; i < 2; ++i) {
        rounded(m_thigh[i],{0,-.5f*kThigh,0},{.159f,kThigh+.074f,.185f},kColPants);
        rounded(m_shin[i],{0,-.5f*kShin,0},{.127f,kShin+.059f,.144f},kColPants);
        rounded(m_foot[i],{0,-.028f,-.060f},{.115f,.096f,.256f},kColDark);
        add(m_thigh[i], RigMesh::Thigh, identity, kColPants, player);
        add(m_shin[i], RigMesh::Shin, identity, kColPants, player);
        add(m_foot[i], RigMesh::Shoe, identity, kColDark, player);
    }
    // 骑行手臂：肩在躯干上，手在车把上（仅 kNpc | kPlayer）
    std::vector<glm::mat4> rest;
    m_rig.world(glm::mat4(1.0f), m_rest, rest);
    const glm::mat4 toTorso = glm::inverse(rest[static_cast<size_t>(m_torso)]);
    for (int i = 0; i < 2; ++i) {
        const float sx = i == 0 ? -1.0f : 1.0f;
        const glm::vec3 shoulder(0.21f * sx, 0.50f, 0.0f);  // 躯干坐标系
        const glm::vec3 hand = glm::vec3(toTorso * glm::vec4(kHand.x * sx, kHand.y, kHand.z, 1.0f));
        const glm::vec3 e = elbow(shoulder, hand, kUpperArm, kForearm, glm::vec3(0.6f * sx, -1.0f, 0.5f));
        // 肩头和胸前深色拼片同色，沿两段臂轴延伸，肘侧略重叠。
        rounded(m_torso,shoulder+glm::vec3(0,-.02f,0),{.152f,.161f,.166f},kColPanel);
        add(m_torso,RigMesh::Rounded,segment(shoulder,e,.131f)*glm::scale(identity,{1,1.16f,1}),kColJacket,kNpc);
        add(m_torso,RigMesh::Rounded,segment(e,hand,.106f)*glm::scale(identity,{1,1.15f,1}),kColJacket,kNpc);
        rounded(m_torso,hand,glm::vec3(.098f),kColDark);

        // 袖管沿局部 -Y 延伸，起点对准肩或肘，末端始终落在下一关节。
        auto sleeve = [](glm::vec3 a, glm::vec3 b, float length) {
            auto m = segment(b, a, 1.f);
            m[1] /= length;
            m[3] = glm::vec4(a,1);
            return m;
        };
        const auto wrist = glm::translate(identity, glm::vec3(0,-kForearm,0));
        const auto fore = sleeve(e, hand, kForearm);
        add(m_torso, RigMesh::Sleeve, sleeve(shoulder, e, kUpperArm), kColJacket, kPlayer);
        add(m_torso, RigMesh::Forearm, fore, kColJacket, kPlayer);
        add(m_torso, RigMesh::Glove, fore*wrist, kColDark, kPlayer);
        add(m_arm[i], RigMesh::Sleeve, identity, kColJacket, kSettle);
        add(m_forearm[i], RigMesh::Forearm, identity, kColJacket, kSettle);
        add(m_forearm[i], RigMesh::Glove, wrist, kColDark, kSettle);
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

bool RiderRig::isRiderNode(int node) const {
    return node >= m_pelvis;
}

glm::vec3 RiderRig::settleAnkle(const std::vector<glm::vec3>& euler, const glm::vec3& pelvisOffset, int side) const {
    const glm::mat4 riderRoot = glm::translate(glm::mat4(1.0f), pelvisOffset);
    m_rig.world(riderRoot, euler, m_worldRider);
    return glm::vec3(m_worldRider[static_cast<size_t>(m_foot[side > 0 ? 1 : 0])][3]);
}

void RiderRig::poseSettle(float progress, std::vector<glm::vec3>& euler, glm::vec3& pelvisOffset_out,
                          float& lidAngle_out) const {
    // T027 下车开箱关键帧动画（车身坐标系：x 右、y 上、z 后；车头 -z，车尾外卖箱在 z ≈ +0.22）。
    // 角度约定（同 solveLeg）：
    //   · 腿/臂自然下垂 = 0；Rx(a) > 0 往前(-z)抬，Rx(a) < 0 往后(+z)摆；Rz(c) > 0 往右(+x)，< 0 往左(-x)
    //   · 骨盆站直时 y = 0.885（pelvisOffset.y = +0.025），鞋底正好落在地面 y = 0，不穿地
    // 4 段互斥关键帧，每段端点平滑衔接：
    //   [0.00, 0.16] 左脚落地支撑，松开车把
    //   [0.16, 0.38] 右腿抬高跨过车座，身体移到车身左侧站稳
    //   [0.38, 0.65] 沿车身左侧迈两步走到车尾外卖箱旁并转身面向箱子（-π/2 → 朝 +x）
    //   [0.65, 1.00] 站在箱子左侧微前倾，抬起双臂把箱盖掀开 110°（lidAngle_out 0 → 1）

    auto smooth = [](float u) -> float {
        u = std::clamp(u, 0.0f, 1.0f);
        return u * u * (3.0f - 2.0f * u);
    };
    auto mixf = [](float a, float b, float t) -> float { return a + (b - a) * t; };

    euler = m_rest;
    const float p = std::clamp(progress, 0.0f, 1.0f);
    lidAngle_out = 0.0f;
    pelvisOffset_out = glm::vec3(0.0f);

    const size_t pel = static_cast<size_t>(m_pelvis);
    const size_t tor = static_cast<size_t>(m_torso);
    const size_t hed = static_cast<size_t>(m_head);
    const size_t thL = static_cast<size_t>(m_thigh[0]), thR = static_cast<size_t>(m_thigh[1]);
    const size_t shL = static_cast<size_t>(m_shin[0]),  shR = static_cast<size_t>(m_shin[1]);
    const size_t ftL = static_cast<size_t>(m_foot[0]),  ftR = static_cast<size_t>(m_foot[1]);
    const size_t arL = static_cast<size_t>(m_arm[0]),   arR = static_cast<size_t>(m_arm[1]);
    const size_t faL = static_cast<size_t>(m_forearm[0]), faR = static_cast<size_t>(m_forearm[1]);

    // 关键姿势常数
    constexpr float kStandY = 0.025f;             // kHip.y(0.86) + 0.025 = 0.885 → 站直鞋底 y = 0.00
    const glm::vec3 kPosRide(0.0f, 0.0f, 0.0f);
    const glm::vec3 kPosPlant(-0.08f, kStandY, 0.0f);
    const glm::vec3 kPosStand(-0.54f, kStandY, -0.02f);       // 车身左侧站稳（z_world = -0.38）
    const glm::vec3 kPosBox(-0.51f, kStandY, 0.51f);          // 车尾外卖箱左侧（对齐箱心 z = +0.15）
    constexpr float kGripArmX = 0.85f, kGripFaX = 0.55f;      // 骑行握车把的肩/肘角
    constexpr float kIdleArmX = 0.06f, kIdleFaX = 0.14f;      // 站立自然下垂的肩/肘角
    constexpr float kReachArmX = 1.15f, kReachFaX = 0.35f;    // 准备掀盖：双手伸到箱盖前沿
    constexpr float kOpenArmX = 2.10f, kOpenFaX = 0.20f;      // 掀开箱盖：双手举起随盖上翻

    if (p < 0.16f) {
        // ---- 段 1：左脚伸出踩地，右脚仍在踏板上 ----
        const float w = smooth(p / 0.16f);
        pelvisOffset_out = glm::mix(kPosRide, kPosPlant, w);
        euler[pel].z = mixf(0.0f, 0.08f, w);
        euler[tor].x = mixf(kTorsoLean, -0.22f, w);
        euler[hed].x = -euler[tor].x;
        // 左腿从踏板伸直踩向左侧地面
        euler[thL].x = mixf(m_seatA, 0.06f, w);
        euler[thL].z = mixf(0.0f, -0.24f, w);
        euler[shL].x = mixf(m_seatK, 0.0f, w);
        euler[ftL].x = -(euler[thL].x + euler[shL].x);
        // 右腿保持踏板
        euler[thR].x = m_seatA;
        euler[shR].x = m_seatK;
        euler[ftR].x = -(m_seatA + m_seatK);
        // 双手松开把手收回一点
        euler[arL].x = mixf(kGripArmX, 0.50f, w);
        euler[arR].x = mixf(kGripArmX, 0.50f, w);
        euler[faL].x = mixf(kGripFaX, 0.35f, w);
        euler[faR].x = mixf(kGripFaX, 0.35f, w);
    } else if (p < 0.38f) {
        // ---- 段 2：右腿抬高跨过车座，身体移到车身左侧站稳 ----
        const float u = (p - 0.16f) / 0.22f;
        const float w = smooth(u);
        const float arc = std::sin(u * kPi);  // 跨腿中段最高弧线
        pelvisOffset_out = glm::mix(kPosPlant, kPosStand, w);
        pelvisOffset_out.y += 0.04f * arc;    // 跨腿时重心略抬，保证脚不碰地
        euler[pel].z = mixf(0.08f, 0.0f, w) + 0.14f * arc;
        euler[pel].y = mixf(0.0f, -0.35f, w);
        euler[tor].x = mixf(-0.22f, 0.0f, w);
        euler[hed].x = -euler[tor].x;
        // 左腿收正到竖直站立
        euler[thL].x = mixf(0.06f, 0.0f, w);
        euler[thL].z = mixf(-0.24f, 0.0f, w);
        euler[shL].x = 0.0f;
        euler[ftL].x = -euler[thL].x;
        // 右腿抬高越过座垫再落下站稳
        euler[thR].x = mixf(m_seatA, 0.0f, w) - 0.85f * arc;
        euler[thR].z = 0.65f * arc;
        euler[shR].x = mixf(m_seatK, 0.0f, w) - 0.55f * arc;
        euler[ftR].x = -(euler[thR].x + euler[shR].x);
        // 双臂自然垂落身体两侧
        euler[arL].x = mixf(0.50f, kIdleArmX, w);
        euler[arR].x = mixf(0.50f, kIdleArmX, w);
        euler[faL].x = mixf(0.35f, kIdleFaX, w);
        euler[faR].x = mixf(0.35f, kIdleFaX, w);
    } else if (p < 0.65f) {
        // ---- 段 3：沿车身左侧迈两步走到车尾外卖箱旁，然后转身面向箱子（+x）----
        const float u = (p - 0.38f) / 0.27f;
        const float w = smooth(u);
        const float walkEnv = std::sin(u * kPi);               // 起止为 0 的步幅包络
        const float stepPhase = std::sin(u * 2.0f * kPi);      // 完整两步摆动
        pelvisOffset_out = glm::mix(kPosStand, kPosBox, w);
        pelvisOffset_out.y += 0.022f * std::abs(stepPhase) * walkEnv;  // 走路轻微起伏，脚绝不穿地
        // 走路时面朝车尾偏右（-2.4 rad），到位后转正面向 +x（-π/2）正对外卖箱
        const float yawWalk = -2.35f;
        const float yawFaceBox = -0.5f * kPi;
        if (u < 0.72f) {
            euler[pel].y = mixf(-0.35f, yawWalk, smooth(u / 0.72f));
        } else {
            euler[pel].y = mixf(yawWalk, yawFaceBox, smooth((u - 0.72f) / 0.28f));
        }
        euler[tor].x = mixf(0.0f, -0.18f, smooth(std::max(0.0f, (u - 0.70f) / 0.30f)));
        euler[hed].x = -euler[tor].x;
        // 双腿前后迈步（a = 0 竖直，±0.32 摆步）
        const float swing = 0.32f * walkEnv * stepPhase;
        euler[thL].x = swing;
        euler[thR].x = -swing;
        euler[shL].x = -0.35f * walkEnv * std::max(0.0f, -stepPhase);  // 抬腿微屈膝
        euler[shR].x = -0.35f * walkEnv * std::max(0.0f,  stepPhase);
        euler[ftL].x = -(euler[thL].x + euler[shL].x);
        euler[ftR].x = -(euler[thR].x + euler[shR].x);
        // 双臂自然反相摆动，末尾抬起准备碰箱盖
        const float prep = smooth(std::max(0.0f, (u - 0.72f) / 0.28f));
        euler[arL].x = mixf(kIdleArmX - 0.28f * walkEnv * stepPhase, kReachArmX, prep);
        euler[arR].x = mixf(kIdleArmX + 0.28f * walkEnv * stepPhase, kReachArmX, prep);
        euler[faL].x = mixf(kIdleFaX, kReachFaX, prep);
        euler[faR].x = mixf(kIdleFaX, kReachFaX, prep);
    } else {
        // ---- 段 4：站定车尾箱旁，抬手把箱盖掀开 110° ----
        const float w = smooth((p - 0.65f) / 0.35f);
        pelvisOffset_out = kPosBox;
        euler[pel].y = -0.5f * kPi;  // 面向 +x（正对黄色外卖箱）
        // 双腿稳稳站直踩地
        euler[thL].x = 0.0f; euler[thR].x = 0.0f;
        euler[shL].x = 0.0f; euler[shR].x = 0.0f;
        euler[ftL].x = 0.0f; euler[ftR].x = 0.0f;
        // 躯干微倾看进箱内，头低头看餐品
        euler[tor].x = mixf(-0.18f, -0.38f, smooth((w - .45f) / .55f));
        euler[hed].x = mixf(0.18f, -0.40f, w);
        // 双臂向上把盖子掀开（略微外展对准箱盖宽度）
        euler[arL].x = mixf(kReachArmX, kOpenArmX, w);
        euler[arR].x = mixf(kReachArmX, kOpenArmX, w);
        euler[arL].z = -0.12f;
        euler[arR].z =  0.12f;
        euler[faL].x = mixf(kReachFaX, kOpenFaX, w);
        euler[faR].x = mixf(kReachFaX, kOpenFaX, w);
        lidAngle_out = w;
    }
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
