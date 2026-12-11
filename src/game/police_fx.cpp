#include "game/police_fx.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

namespace game {
namespace {

constexpr double kOnRoute = 2.0;  // 路线上的点离路口中心这么近就算经过这个路口 m

bool onRoute(const std::vector<glm::dvec2>& route, const glm::dvec2& c) {
    // route[0] 是车、最后一个是目的地，中间的才是路口
    for (size_t i = 1; i + 1 < route.size(); ++i)
        if (glm::length(route[i] - c) < kOnRoute) return true;
    return false;
}

glm::mat4 boxAt(const glm::vec3& c, const glm::vec3& size) {
    return glm::scale(glm::translate(glm::mat4(1.0f), c), size);
}

}  // namespace

std::vector<int> pickPoliceLights(const ride::TrafficLights& lights, const std::vector<glm::dvec2>& route, int count,
                                  core::Pcg32& rng) {
    std::vector<int> out;
    const int n = static_cast<int>(lights.lights().size());
    if (count <= 0 || n == 0) return out;
    std::vector<int> onPath, all;
    for (int i = 0; i < n; ++i) {
        all.push_back(i);
        if (onRoute(route, lights.lights()[static_cast<size_t>(i)].center)) onPath.push_back(i);
    }
    // 第一个从路线上挑（保证这一单一定会经过一个交警路口）
    if (!onPath.empty()) out.push_back(onPath[rng.below(static_cast<std::uint32_t>(onPath.size()))]);
    // 其余的从剩下的有灯路口里不放回地挑（部分 Fisher–Yates）
    std::erase_if(all, [&](int i) { return std::find(out.begin(), out.end(), i) != out.end(); });
    for (size_t k = 0; static_cast<int>(out.size()) < count && k < all.size(); ++k) {
        const size_t j = k + rng.below(static_cast<std::uint32_t>(all.size() - k));
        std::swap(all[k], all[j]);
        out.push_back(all[k]);
    }
    return out;
}

PolicePost placePolice(const ride::TrafficLights& lights, int light, double inset) {
    const ride::TrafficLight& L = lights.lights()[static_cast<size_t>(light)];
    PolicePost p;
    p.light = light;
    p.pos = L.center;
    if (!L.approaches.empty()) {
        // 灯杆已经在一个有街区的转角上（T015 选过），所以那里一定有人行道。从灯杆沿「离开路口」的斜方向再挪 inset：
        // 和灯杆错开，又不会走进车行道
        const glm::dvec2 pole = lights.approaches()[static_cast<size_t>(L.approaches.front())].pole;
        const glm::dvec2 rel = pole - L.center;
        const glm::dvec2 out((rel.x >= 0.0 ? 1.0 : -1.0), (rel.y >= 0.0 ? 1.0 : -1.0));
        p.pos = pole + glm::normalize(out) * inset;
    }
    // 面朝路口中心：正面（−Z）转 yaw 以后是 (−sin yaw, −cos yaw)
    const glm::dvec2 d = L.center - p.pos;
    p.yaw = std::atan2(-d.x, -d.y);
    return p;
}

double policeAheadM(const std::vector<glm::dvec2>& route, const ride::TrafficLights& lights, const std::vector<PolicePost>& posts) {
    double along = 0.0;
    for (size_t i = 1; i < route.size(); ++i) {
        along += glm::length(route[i] - route[i - 1]);
        if (i + 1 == route.size()) break;  // 最后一个是目的地
        for (const PolicePost& p : posts)
            if (glm::length(route[i] - lights.lights()[static_cast<size_t>(p.light)].center) < kOnRoute) return along;
    }
    return -1.0;
}

bool isPoliceLight(const ride::TrafficLights& lights, int approach, const std::vector<PolicePost>& posts) {
    if (approach < 0 || approach >= static_cast<int>(lights.approaches().size())) return false;
    const int light = lights.approaches()[static_cast<size_t>(approach)].light;
    return std::any_of(posts.begin(), posts.end(), [&](const PolicePost& p) { return p.light == light; });
}

// ---------------------------------------------------------------- 模型

PoliceModel::PoliceModel() {
    // 尺寸按一个 1.75 m 的人：腿 0.9、躯干 0.55、头 0.22（m）
    const int pelvis = m_rig.add("pelvis", -1, {0.0f, 0.92f, 0.0f});
    const int torso = m_rig.add("torso", pelvis, {0.0f, 0.0f, 0.0f});
    const int head = m_rig.add("head", torso, {0.0f, 0.6f, 0.0f});
    m_armR = m_rig.add("arm_R", torso, {0.24f, 0.52f, 0.0f});  // 肩关节
    m_armL = m_rig.add("arm_L", torso, {-0.24f, 0.52f, 0.0f});
    const int legL = m_rig.add("leg_L", pelvis, {-0.1f, 0.0f, 0.0f});
    const int legR = m_rig.add("leg_R", pelvis, {0.1f, 0.0f, 0.0f});

    m_parts.push_back({torso, boxAt({0.0f, 0.3f, 0.0f}, {0.4f, 0.6f, 0.24f}), kVest});    // 荧光背心
    m_parts.push_back({torso, boxAt({0.0f, 0.03f, 0.0f}, {0.36f, 0.08f, 0.22f}), kPants});  // 腰带
    m_parts.push_back({head, boxAt({0.0f, 0.11f, 0.0f}, {0.19f, 0.22f, 0.2f}), kSkin});
    m_parts.push_back({head, boxAt({0.0f, 0.245f, -0.02f}, {0.24f, 0.06f, 0.27f}), kWhite});  // 白帽，帽檐朝前
    for (int arm : {m_armR, m_armL}) {
        m_parts.push_back({arm, boxAt({0.0f, -0.27f, 0.0f}, {0.1f, 0.54f, 0.11f}), kVest});
        m_parts.push_back({arm, boxAt({0.0f, -0.6f, 0.0f}, {0.1f, 0.12f, 0.1f}), kWhite});  // 白手套
    }
    for (int leg : {legL, legR}) {
        m_parts.push_back({leg, boxAt({0.0f, -0.45f, 0.0f}, {0.15f, 0.9f, 0.17f}), kPants});
        m_parts.push_back({leg, boxAt({0.0f, -0.88f, -0.04f}, {0.13f, 0.06f, 0.26f}), kPants});  // 鞋
    }

    // 右臂绕 z 往外抬（Rz 正：朝下的手臂转向 +x），0 → 1.45 rad（约 83°）→ 停 → 放下；左臂轻轻摆
    using gfx::hier::Key;
    using gfx::hier::Track;
    // 抬臂、停住用「两边低一点、中间一个最高点」的三帧：中间那帧两侧的值相同，Catmull-Rom 在那里的斜率是 0，
    // 不会像两帧相同的值那样在中间冲过头（两帧都是 1.45 时中间会冲到 1.64）
    m_wave.tracks.push_back(Track({{0.0f, 0.05f}, {0.9f, 1.4f}, {1.45f, 1.45f}, {2.0f, 1.4f}, {2.9f, 0.05f}}, true, kPeriod));
    m_wave.tracks.push_back(Track({{0.0f, 0.0f}, {1.0f, 0.12f}, {2.0f, 0.0f}, {3.0f, -0.08f}}, true, kPeriod));
    m_wave.channels.push_back({m_armR, 2, 0, 0.0f, 1.0f});
    m_wave.channels.push_back({m_armL, 0, 1, 0.0f, 1.0f});
    m_world.resize(static_cast<size_t>(m_rig.size()));
}

void PoliceModel::pose(float t, std::vector<glm::vec3>& euler) const {
    euler.assign(static_cast<size_t>(m_rig.size()), glm::vec3(0.0f));
    m_wave.apply(t, euler);
}

}  // namespace game
