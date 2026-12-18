#pragma once
#include <array>

#include "game/rider_rig.h"
#include "gfx/shader.h"

namespace game {

// 一个关节上的不同布片随同一矩阵运动。按颜色合并，沿用现有 PBR 和阴影通道。
enum class Finish { Base, Ink, Amber, Tape, Shell, Panel, Glass, Count };
constexpr size_t kFinishCount = static_cast<size_t>(Finish::Count);
struct CharacterSurface {
    std::vector<gfx::Vertex> vertices;
    std::vector<uint32_t> indices;
};
using CharacterPart = std::array<CharacterSurface, kFinishCount>;
CharacterPart buildCharacterPart(RigMesh mesh);
// NPC 共用的单位圆肩体，沿 Y 放样，长宽高由实例矩阵决定。
const CharacterSurface& roundedBody();
// 双肘在躯干坐标系的位置，沿夹克袖笼向两肘放样。重复调用时复用缓存。
using Elbows = std::array<glm::vec3,2>;
void buildSleeves(CharacterPart& part, const Elbows& elbows);

class PlayerMeshes {
public:
    ~PlayerMeshes();
    void create();
    void draw(RigMesh mesh, gfx::Shader& shader, glm::vec3 base, float cloth, float shell) const;
    void drawSleeves(const Elbows& elbows, gfx::Shader& shader, glm::vec3 base, float cloth);

private:
    static constexpr int kFirst = static_cast<int>(RigMesh::Head);
    CharacterPart m_sleeves;
    Elbows m_elbows{};
    unsigned m_vao = 0, m_vbo = 0, m_ebo = 0;
    std::array<std::array<gfx::Mesh, kFinishCount>, static_cast<int>(RigMesh::Count) - kFirst> m_pieces;
};

}  // namespace game
