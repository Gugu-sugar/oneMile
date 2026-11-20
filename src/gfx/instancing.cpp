#include "gfx/instancing.h"

#include <glad/gl.h>

#include <cstddef>

namespace gfx {

InstancedMesh::~InstancedMesh() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_ebo) glDeleteBuffers(1, &m_ebo);
    if (m_ibo) glDeleteBuffers(1, &m_ibo);
}

void InstancedMesh::create(const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices) {
    // 网格部分和 gfx::Mesh 一样（约 15 行重复，见 F004）
    glCreateBuffers(1, &m_vbo);
    glNamedBufferStorage(m_vbo, static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)), vertices.data(), 0);
    glCreateBuffers(1, &m_ebo);
    glNamedBufferStorage(m_ebo, static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)), indices.data(), 0);
    glCreateVertexArrays(1, &m_vao);
    glVertexArrayVertexBuffer(m_vao, 0, m_vbo, 0, sizeof(Vertex));
    glVertexArrayElementBuffer(m_vao, m_ebo);
    glEnableVertexArrayAttrib(m_vao, 0);
    glVertexArrayAttribFormat(m_vao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, pos));
    glVertexArrayAttribBinding(m_vao, 0, 0);
    glEnableVertexArrayAttrib(m_vao, 1);
    glVertexArrayAttribFormat(m_vao, 1, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, normal));
    glVertexArrayAttribBinding(m_vao, 1, 0);
    m_indexCount = static_cast<int>(indices.size());

    // 实例部分：绑定点 1，每个实例前进 sizeof(InstanceData) 字节（divisor = 1）。
    // 一个顶点属性最多 4 个分量，所以 mat4 要拆成 4 个 vec4 属性（location 2–5，每列一个）
    glCreateBuffers(1, &m_ibo);
    glVertexArrayBindingDivisor(m_vao, 1, 1);
    for (int col = 0; col < 4; ++col) {
        const unsigned loc = 2u + static_cast<unsigned>(col);
        glEnableVertexArrayAttrib(m_vao, loc);
        glVertexArrayAttribFormat(m_vao, loc, 4, GL_FLOAT, GL_FALSE,
                                  static_cast<GLuint>(offsetof(InstanceData, model) + sizeof(glm::vec4) * col));
        glVertexArrayAttribBinding(m_vao, loc, 1);
    }
    glEnableVertexArrayAttrib(m_vao, 6);
    glVertexArrayAttribFormat(m_vao, 6, 3, GL_FLOAT, GL_FALSE, offsetof(InstanceData, color));
    glVertexArrayAttribBinding(m_vao, 6, 1);
}

void InstancedMesh::setInstances(const std::vector<InstanceData>& inst) {
    m_count = static_cast<int>(inst.size());
    if (inst.empty() || !m_ibo) return;
    const auto bytes = static_cast<GLsizeiptr>(inst.size() * sizeof(InstanceData));
    if (inst.size() > m_capacity) {
        // 不够大：重新分配（GL_DYNAMIC_DRAW = 每帧都会改）。容量翻倍，避免每帧都重分配
        m_capacity = inst.size() * 2;
        glNamedBufferData(m_ibo, static_cast<GLsizeiptr>(m_capacity * sizeof(InstanceData)), nullptr, GL_DYNAMIC_DRAW);
        glVertexArrayVertexBuffer(m_vao, 1, m_ibo, 0, sizeof(InstanceData));
    }
    glNamedBufferSubData(m_ibo, 0, bytes, inst.data());
}

void InstancedMesh::draw() const {
    if (m_count <= 0 || !m_vao) return;
    glBindVertexArray(m_vao);
    glDrawElementsInstanced(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr, m_count);
    ++m_drawCalls;
}

}  // namespace gfx
