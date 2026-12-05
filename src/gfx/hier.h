#pragma once
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace gfx::hier {

// T018 层级模型 + 关键帧（纯数学，不碰 GL，可单元测试）。原理见 docs/algorithms/hierarchical-animation.md。
//
// ── 零件树 ──
// 每个节点存「相对父节点」的静止变换：平移 t（父节点坐标系里的位置）。动画时再叠一个转角 e（欧拉角，弧度）：
//     local[i] = T(t[i]) · Ry(e.y) · Rz(e.z) · Rx(e.x)
// 先绕 x（俯仰，比如大腿前后摆），再绕 z（侧摆，比如腿往外伸），最后绕 y（偏航，比如扭头）。
// 世界矩阵沿着树往下乘：
//     world[i] = world[parent(i)] · local[i]      （根节点的 parent = −1，用传进来的 root 矩阵）
// 节点按「父节点一定排在子节点前面」的顺序加进来，所以从前往后算一遍就行，不用递归。
// 这就是课上「模型变换 = 一串矩阵连乘」，只是多了一层层往下传：转大腿，膝盖、小腿、脚都跟着转。
struct Node {
    std::string name;
    int parent = -1;
    glm::vec3 t{0.0f};  // 相对父节点的平移
};

// 一个节点的局部矩阵 T(t) · Ry · Rz · Rx
glm::mat4 localMatrix(const glm::vec3& t, const glm::vec3& euler);

class Rig {
public:
    // 返回新节点的编号；parent 必须是已经加过的节点（或 −1 = 挂在根上）
    int add(const std::string& name, int parent, const glm::vec3& t);
    int size() const { return static_cast<int>(m_nodes.size()); }
    const Node& node(int i) const { return m_nodes[static_cast<size_t>(i)]; }
    int find(const std::string& name) const;  // 找不到返回 −1
    // 所有节点的世界矩阵。euler 为空时全取 0（静止姿势），否则长度必须等于 size()
    void world(const glm::mat4& root, const std::vector<glm::vec3>& euler, std::vector<glm::mat4>& out) const;

private:
    std::vector<Node> m_nodes;
};

// ── 关键帧轨道 ──
// 一条轨道 = 若干 (时刻 τ, 数值 v)，τ 递增。τ 不一定是时间：蹬车用的是踏板转角（度），扭头用的是进度 0..1。
// 两帧之间用 Catmull-Rom 样条：曲线经过每一个关键帧，并且在关键帧处一阶导数连续（蹬车不会一顿一顿）。
// 第 k 段 [τk, τk+1] 上，u = (τ − τk) / (τk+1 − τk)，用三次 Hermite 基函数：
//     v(u) = h00·vk + h10·Δ·mk + h01·vk+1 + h11·Δ·mk+1,   Δ = τk+1 − τk
//     h00 = 2u³ − 3u² + 1,  h10 = u³ − 2u² + u,  h01 = −2u³ + 3u²,  h11 = u³ − u²
// 关键帧处的斜率取相邻两帧的差商（Catmull-Rom 的做法）：mk = (vk+1 − vk−1) / (τk+1 − τk−1)。
// 关键帧等间距时就是课本上的 v = ½[2v1 + (−v0 + v2)u + (2v0 − 5v1 + 4v2 − v3)u² + (−v0 + 3v1 − 3v2 + v3)u³]。
//   · loop = true：首尾相接，周期 period（最后一帧之后接回第一帧 + period），τ 先对 period 取模
//   · loop = false：τ 超出首尾时取首尾的值；端点的斜率用单侧差商
// linear = true 时改成线性插值（v = vk + (vk+1 − vk)·u），给「伸出 → 保持 → 收回」这种要求不超调的轨道用。
struct Key {
    float t = 0.0f;
    float v = 0.0f;
};

class Track {
public:
    Track() = default;
    Track(std::vector<Key> keys, bool loop = false, float period = 0.0f, bool linear = false);
    float sample(float t) const;
    const std::vector<Key>& keys() const { return m_keys; }
    bool loop() const { return m_loop; }

private:
    std::vector<Key> m_keys;
    bool m_loop = false, m_linear = false;
    float m_period = 0.0f;
};

// 等间距 Catmull-Rom（u ∈ [0,1]，在 p1 和 p2 之间）。Track 在等间距时和它完全相同（单元测试对照）
float catmullRom(float p0, float p1, float p2, float p3, float u);

// ── 片段 ──
// 一个片段 = 几个通道，每个通道用一条轨道驱动某个节点的某个转轴。phase 让两条腿共用同一组轨道、差半圈。
struct Channel {
    int node = -1;
    int axis = 0;      // 0 = x（俯仰），1 = y（偏航），2 = z（侧摆）
    int track = -1;    // Clip::tracks 的下标
    float phase = 0.0f;
    float scale = 1.0f;  // 取样值乘这个数（左右对称的侧摆用 ±1）
};

struct Clip {
    std::vector<Track> tracks;
    std::vector<Channel> channels;
    // 在 τ 处取样，把每个通道的值加到 euler 上（加，不是覆盖：几个片段可以叠在一起）
    void apply(float t, std::vector<glm::vec3>& euler, float weight = 1.0f) const;
};

}  // namespace gfx::hier
