#include "gfx/mesh.h"

#include <glad/gl.h>

#include <cstddef>

namespace gfx {

Mesh::~Mesh() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_ebo) glDeleteBuffers(1, &m_ebo);
}

void Mesh::create(const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices) {
    // DSA（Direct State Access，GL 4.5）：直接对对象 id 操作，不用先 bind 再改
    glCreateBuffers(1, &m_vbo);
    glNamedBufferStorage(m_vbo, static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)), vertices.data(), 0);
    glCreateBuffers(1, &m_ebo);
    glNamedBufferStorage(m_ebo, static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)), indices.data(), 0);

    // VAO 记录「顶点数据长什么样」：属性 0 = 位置（3 个 float），属性 1 = 法线（3 个 float），
    // 它们交错存放在同一个缓冲里，每个顶点占 sizeof(Vertex) 字节。着色器里的 layout(location=N) 与此对应。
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
}

void Mesh::draw() const {
    glBindVertexArray(m_vao);
    glDrawElements(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr);
}

void Mesh::cubeData(std::vector<Vertex>& v, std::vector<uint32_t>& idx) {
    v.clear();
    idx.clear();
    // 6 个面：法线 n，以及面内两个方向 a、b（a × b = n，保证从外面看是逆时针）
    const glm::vec3 faces[6][3] = {
        {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}},  {{-1, 0, 0}, {0, 0, 1}, {0, 1, 0}},
        {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}},  {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
        {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},   {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}},
    };
    for (const auto& f : faces) {
        const glm::vec3 n = f[0], a = f[1], b = f[2];
        const auto base = static_cast<uint32_t>(v.size());
        const glm::vec3 c = n * 0.5f;
        v.push_back({c - a * 0.5f - b * 0.5f, n});
        v.push_back({c + a * 0.5f - b * 0.5f, n});
        v.push_back({c + a * 0.5f + b * 0.5f, n});
        v.push_back({c - a * 0.5f + b * 0.5f, n});
        idx.insert(idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
    }
}

void Mesh::planeData(float size, std::vector<Vertex>& v, std::vector<uint32_t>& idx) {
    const float h = size * 0.5f;
    const glm::vec3 n(0, 1, 0);
    v = {{{-h, 0, h}, n}, {{h, 0, h}, n}, {{h, 0, -h}, n}, {{-h, 0, -h}, n}};
    idx = {0, 1, 2, 0, 2, 3};
}

}  // namespace gfx
