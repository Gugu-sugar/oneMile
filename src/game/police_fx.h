#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "core/rng.h"
#include "gfx/hier.h"
#include "ride/traffic.h"

namespace game {

// T026 交警路口（第 3 单）。纯逻辑部分（挑路口、站位、沿路线还有多远）不碰 GL，可以单元测试；
// 画法是一棵层级模型（gfx::hier，T018 同一套）+ 一段「右臂抬起指挥 → 放下」的关键帧循环。
//
// 规则（卡片默认假设 4–6）：
//   · 只放在有红绿灯的路口；每单开始时从订单随机流的独立子流里挑 count 个，至少一个在本单最短路线经过的路口里。
//   · 在有交警的路口闯红灯（判定照 D058 ⑤，RedRunDetector）记一次罚款；交警不追人、不进碰撞。

struct PolicePost {
    int light = -1;           // TrafficLights::lights() 的下标
    glm::dvec2 pos{0.0};      // 站的位置（路口一角的人行道上）
    double yaw = 0.0;         // 朝向：面朝路口中心（航向约定同车：0 = 朝 −Z，左转增大）
};

// 挑 count 个有灯的路口（下标不重复，按挑出来的顺序）。route = NavInfo::route（车 → 途经路口 → 目的地）。
// 路线上有灯的路口不为空时，第一个一定从那里面挑；其余从全部有灯路口里挑。路口比 count 少时全给
std::vector<int> pickPoliceLights(const ride::TrafficLights& lights, const std::vector<glm::dvec2>& route, int count,
                                  core::Pcg32& rng);

// 交警站在路口第一盏灯的灯杆旁边：从灯杆再往人行道里（离开路口的斜方向）挪 inset，面朝路口中心
PolicePost placePolice(const ride::TrafficLights& lights, int light, double inset);

// 沿路线（route[0] 是车）走到第一个有交警的路口还有多远 m；路线上没有交警路口返回 −1
double policeAheadM(const std::vector<glm::dvec2>& route, const ride::TrafficLights& lights, const std::vector<PolicePost>& posts);

// 这一步闯的红灯（RedRunDetector 返回的来车方向）是不是交警路口
bool isPoliceLight(const ride::TrafficLights& lights, int approach, const std::vector<PolicePost>& posts);

// ---- 模型：站着的交警（近档共用圆肩体），原点在两脚之间的地面，正面朝 −Z ----
//     root ── pelvis ─┬─ torso ─┬─ head          （头 + 白帽）
//                     │         ├─ arm_R         （右臂：抬起指挥）
//                     │         └─ arm_L
//                     ├─ leg_L
//                     └─ leg_R
// 动画（4 s 一圈，Catmull-Rom）：右臂从身侧往外抬到接近水平、停一下、放下；左臂跟着轻轻摆一点
class PoliceModel {
public:
    enum Color : int { kVest = 0, kPants, kSkin, kWhite, kColorCount };
    struct Part {
        int node = 0;
        glm::mat4 local{1.0f};  // 单位圆肩体 → 这块零件（相对节点）
        int color = kVest;
    };
    static constexpr float kPeriod = 4.0f;  // 指挥动作一圈多少秒

    PoliceModel();
    // 时刻 t（秒，按场景的物理时间，回放能复现）的姿势
    void pose(float t, std::vector<glm::vec3>& euler) const;
    // 把零件交给 f(model, color)。root = 世界 ← 交警
    template <class F>
    void emit(const glm::mat4& root, const std::vector<glm::vec3>& euler, F&& f) const {
        m_rig.world(root, euler, m_world);
        for (const Part& p : m_parts) f(m_world[static_cast<size_t>(p.node)] * p.local, p.color);
    }
    const gfx::hier::Rig& rig() const { return m_rig; }
    int armR() const { return m_armR; }

private:
    gfx::hier::Rig m_rig;
    gfx::hier::Clip m_wave;
    std::vector<Part> m_parts;
    int m_armR = -1, m_armL = -1;
    mutable std::vector<glm::mat4> m_world;
};

}  // namespace game
