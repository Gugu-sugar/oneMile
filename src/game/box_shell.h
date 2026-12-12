#pragma once

#include <array>
#include <optional>
#include "gfx/mesh.h"

namespace box { struct BoxGeometry; }

namespace game {

// 外景沿用箱内坐标，原点在内腔中心，+z 朝车尾。按刚体和材质分批，盖角变化无需重建顶点。
struct BoxShell {
    static constexpr float baseDepth = .032f;
    enum Part { Body, Trim, Foil, Reflector, RearBody, RearTrim, RearFoil, RearReflector, Lid, Seal, Liner, Pin, Count };
    struct Batch {
        std::vector<gfx::Vertex> vertices;
        std::vector<uint32_t> indices;
    };
    using Geometry = std::array<Batch, Count>;
    static glm::vec3 grip(const box::BoxGeometry& g, float degrees, bool moving);
    static Geometry build(const box::BoxGeometry& g);
    static glm::vec3 hinge(const box::BoxGeometry& g);
    static glm::mat4 lidTransform(const box::BoxGeometry& g, float degrees);

    void prepare(const box::BoxGeometry& g);
    void draw(Part part) const { m_mesh[part]->draw(); }

private:
    std::array<std::optional<gfx::Mesh>, Count> m_mesh;
    float m_width = 0, m_height = 0;
};

}  // namespace game
