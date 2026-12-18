#pragma once
#include <array>
#include "gfx/instancing.h"
#include "gfx/shader.h"

namespace game::trees {
// 参数化 L-system 的 F 段。父段下标小于子段，接点以米为单位。
struct Branch {
    glm::vec3 start, end, bend;
    float radius, tip;
    int parent, level;
    unsigned path;
};
struct Shape {
    std::vector<Branch> wood;
    std::vector<Branch> shoots;
};
struct Geometry {
    std::vector<gfx::Vertex> vertices;
    std::vector<uint32_t> indices;
};
Shape grow(uint64_t seed, unsigned slot);
Geometry sweep(const Shape& shape, int lod);
Geometry blade(int lod);
std::vector<gfx::InstanceData> foliage(const Shape& shape, int lod);

struct Work { int draws=0, tris=0, leaves=0; };
class Grove {
public:
    void clear();
    void plant(uint64_t seed, int side, int slot, glm::vec3 root);
    void select(glm::vec3 eye);
    Work draw(gfx::Shader& shader, const glm::mat4& clip, bool shadow);
private:
    static constexpr int kShapes = 4;
    struct Site {
        glm::vec3 center;
        float radius;
        int shape, lod = -1;
        gfx::InstanceData trunk;
        std::array<std::vector<gfx::InstanceData>,3> leaves;
    };
    struct Model {
        gfx::InstancedMesh wood[3];
        std::vector<gfx::InstanceData> leaves[3];
        float radius = 0;
    };
    Model m_models[kShapes];
    gfx::InstancedMesh m_leaf[3];
    std::vector<Site> m_sites;
    std::vector<gfx::InstanceData> m_visible;
    int m_lastCount[3] = {-1,-1,-1};
};
} // namespace game::trees
