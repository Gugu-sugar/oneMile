#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "gfx/mesh.h"

namespace gfx {

// 每个实例的数据（D043）：模型矩阵 + 颜色，共 19 个 float。
// 矩阵能表示任意平移、旋转、缩放，所以楼房、路面、以后斜着放的杂物都能用同一种实例格式。
struct InstanceData {
    glm::mat4 model{1.0f};
    glm::vec3 color{1.0f};
};
static_assert(sizeof(InstanceData) == 19 * sizeof(float), "实例数据必须紧密排列，着色器按 19 个 float 读");

// 实例化绘制（T010）：同一个网格画很多份，一次 draw call。
//
// 不用实例化时，画 300 栋楼要循环 300 次「设 uModel、设 uColor、glDrawElements」，
// 每次 draw call 都要 CPU 和驱动做一遍准备工作，楼一多 CPU 就成了瓶颈。
// 实例化把每栋楼不同的那部分（模型矩阵、颜色）放进一个「实例缓冲」，
// 用 glVertexArrayBindingDivisor(…, 1) 告诉 GPU：这些属性每画完一个实例才前进一格，
// 而不是每个顶点前进一格。然后一次 glDrawElementsInstanced(…, N) 画完 N 份。
// 顶点着色器里用实例属性代替原来的 uniform uModel / uColor（shaders/instanced.vert）。
//
// 属性布局：0 = 位置，1 = 法线（来自网格，每顶点）；2–5 = 模型矩阵的 4 列，6 = 颜色（每实例）。
// 需要 GL 上下文：在场景第一次 render 时 create()。
class InstancedMesh {
public:
    InstancedMesh() = default;
    ~InstancedMesh();
    InstancedMesh(const InstancedMesh&) = delete;
    InstancedMesh& operator=(const InstancedMesh&) = delete;

    void create(const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices);
    bool valid() const { return m_vao != 0; }

    // 上传这一帧要画的实例（剔除之后的）。缓冲不够大时重新分配
    void setInstances(const std::vector<InstanceData>& instances);
    // 一次 draw call 画完所有实例；实例数为 0 时什么都不做
    void draw() const;
    int instanceCount() const { return m_count; }
    int indexCount() const { return m_indexCount; }  // 网格的索引数（三角形数 = 它 / 3）
    // 本次运行累计发出的 draw call 次数（自测：每帧应恰好 +1）
    long long drawCalls() const { return m_drawCalls; }

private:
    unsigned m_vao = 0, m_vbo = 0, m_ebo = 0, m_ibo = 0;
    int m_indexCount = 0;
    int m_count = 0;
    size_t m_capacity = 0;  // 实例缓冲能放多少个实例
    mutable long long m_drawCalls = 0;
};

}  // namespace gfx
