#include "gfx/hier.h"

#include <cassert>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

namespace gfx::hier {

glm::mat4 localMatrix(const glm::vec3& t, const glm::vec3& e) {
    glm::mat4 m = glm::translate(glm::mat4(1.0f), t);
    if (e.y != 0.0f) m = glm::rotate(m, e.y, glm::vec3(0.0f, 1.0f, 0.0f));
    if (e.z != 0.0f) m = glm::rotate(m, e.z, glm::vec3(0.0f, 0.0f, 1.0f));
    if (e.x != 0.0f) m = glm::rotate(m, e.x, glm::vec3(1.0f, 0.0f, 0.0f));
    return m;
}

int Rig::add(const std::string& name, int parent, const glm::vec3& t) {
    assert(parent < size());  // 父节点必须先加
    m_nodes.push_back(Node{name, parent, t});
    return size() - 1;
}

int Rig::find(const std::string& name) const {
    for (int i = 0; i < size(); ++i)
        if (m_nodes[static_cast<size_t>(i)].name == name) return i;
    return -1;
}

void Rig::world(const glm::mat4& root, const std::vector<glm::vec3>& euler, std::vector<glm::mat4>& out) const {
    assert(euler.empty() || static_cast<int>(euler.size()) == size());
    out.resize(m_nodes.size());
    for (size_t i = 0; i < m_nodes.size(); ++i) {
        const Node& n = m_nodes[i];
        const glm::vec3 e = euler.empty() ? glm::vec3(0.0f) : euler[i];
        // 父节点排在前面，out[parent] 已经算好了
        const glm::mat4& parent = n.parent < 0 ? root : out[static_cast<size_t>(n.parent)];
        out[i] = parent * localMatrix(n.t, e);
    }
}

float catmullRom(float p0, float p1, float p2, float p3, float u) {
    const float u2 = u * u, u3 = u2 * u;
    return 0.5f * (2.0f * p1 + (-p0 + p2) * u + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * u2 +
                   (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * u3);
}

Track::Track(std::vector<Key> keys, bool loop, float period, bool linear)
    : m_keys(std::move(keys)), m_loop(loop), m_linear(linear), m_period(period) {
    assert(!m_keys.empty());
    assert(!m_loop || m_period > m_keys.back().t - m_keys.front().t);
}

float Track::sample(float t) const {
    const int n = static_cast<int>(m_keys.size());
    if (n == 1) return m_keys[0].v;
    const float t0 = m_keys.front().t;
    if (m_loop) {
        // 取模到 [t0, t0 + period)
        t = t0 + std::fmod(t - t0, m_period);
        if (t < t0) t += m_period;
    } else {
        if (t <= t0) return m_keys.front().v;
        if (t >= m_keys.back().t) return m_keys.back().v;
    }
    // 第 j 个关键帧（j 可以越界：循环时绕回并加减一个周期；不循环时返回空）
    auto key = [&](int j, Key& out) -> bool {
        if (j >= 0 && j < n) {
            out = m_keys[static_cast<size_t>(j)];
            return true;
        }
        if (!m_loop) return false;
        const int w = ((j % n) + n) % n;
        out = m_keys[static_cast<size_t>(w)];
        out.t += m_period * static_cast<float>((j - w) / n);
        return true;
    };
    // 找段 k：τk ≤ t < τk+1（循环时最后一段接回第一帧 + 周期）
    int k = n - 1;
    for (int j = 0; j + 1 < n; ++j)
        if (t < m_keys[static_cast<size_t>(j + 1)].t) {
            k = j;
            break;
        }
    Key a, b;
    key(k, a);
    key(k + 1, b);
    const float d = b.t - a.t;
    const float u = (t - a.t) / d;
    if (m_linear) return a.v + (b.v - a.v) * u;
    // 关键帧处的斜率：两侧都有邻居时取跨两段的差商；端点（不循环）用单侧差商
    auto slope = [&](int j, const Key& self) -> float {
        Key prev, next;
        const bool hp = key(j - 1, prev), hn = key(j + 1, next);
        if (hp && hn) return (next.v - prev.v) / (next.t - prev.t);
        if (hn) return (next.v - self.v) / (next.t - self.t);
        return (self.v - prev.v) / (self.t - prev.t);
    };
    const float ma = slope(k, a), mb = slope(k + 1, b);
    const float u2 = u * u, u3 = u2 * u;
    const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f, h10 = u3 - 2.0f * u2 + u;
    const float h01 = -2.0f * u3 + 3.0f * u2, h11 = u3 - u2;
    return h00 * a.v + h10 * d * ma + h01 * b.v + h11 * d * mb;
}

void Clip::apply(float t, std::vector<glm::vec3>& euler, float weight) const {
    for (const Channel& c : channels) {
        const float v = tracks[static_cast<size_t>(c.track)].sample(t + c.phase) * c.scale * weight;
        euler[static_cast<size_t>(c.node)][c.axis] += v;
    }
}

}  // namespace gfx::hier
