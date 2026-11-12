#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

namespace gfx {

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
};

// 一块放在显存里的三角网格：顶点缓冲（VBO）+ 索引缓冲（EBO）+ 描述数据格式的 VAO。
// 数据只在 create() 时上传一次，之后每帧 draw() 只是告诉 GPU「用这些数据画三角形」。
// 需要 GL 上下文：在场景第一次 render 时创建。
class Mesh {
public:
    Mesh() = default;
    ~Mesh();
    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;

    void create(const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices);
    void draw() const;
    bool valid() const { return m_vao != 0; }

    // 单位立方体：中心在原点，边长 1，每个面 4 个顶点（各自带面法线，所以棱角分明）
    static void cubeData(std::vector<Vertex>& v, std::vector<uint32_t>& i);
    // XZ 平面上的正方形，边长 size，法线朝 +Y
    static void planeData(float size, std::vector<Vertex>& v, std::vector<uint32_t>& i);

private:
    unsigned m_vao = 0, m_vbo = 0, m_ebo = 0;
    int m_indexCount = 0;
};

}  // namespace gfx
