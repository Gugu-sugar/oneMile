#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "box/soup_swe.h"

namespace box {

// 汤面网格的一个顶点（T006）。每个格子的中心一个顶点，N×N 个。
struct SoupVertex {
    glm::vec3 pos;     // 箱子坐标系
    glm::vec3 normal;  // 由相邻格子的高度差算出，波纹的明暗全靠它
    float depth;       // 这一点的水深 m（汤面 − 碗底）；≤ 0 的地方没有汤，片元着色器里丢弃
};

// 把高度场变成顶点（纯 CPU，可单元测试）。
//  · prevDepths：上一个物理步的水深，渲染时按 alpha 在两步之间插值（传 nullptr 或尺寸不符就不插值）
//  · yBase：碗内壁最低点在箱子坐标系里的高度（模拟的原点在碗底）
// 干的格子怎么办：把旁边有汤的格子的汤面「平着延伸」过去，水深 = 延伸的汤面 − 碗底（是负数）。
// 这样三角形内插值出的水深恰好在汤面与碗壁相交的地方过零，水线是平滑的曲线而不是锯齿。
//  · dryDepth：水深小于它的格子按「干」画（挂在碗壁上的薄水膜不画：它厚薄不匀，画出来是毛糙的碎片，
//    着了色又像垫在汤下面的另一层液体，修订 2）
void buildSoupSurface(const SoupSwe& soup, const std::vector<double>* prevDepths, double alpha, float yBase,
                      double dryDepth, std::vector<SoupVertex>& out);
// 网格的三角形索引（只和 N 有关，从上方看是逆时针）
void soupSurfaceIndices(int n, std::vector<uint32_t>& idx);

// 放在显存里的汤面网格。和 gfx::Mesh 的区别：顶点每帧都变，所以缓冲建成「可更新」的，每帧重传一次顶点。
// 需要 GL 上下文，在第一次 render 时创建。
class SoupSurfaceGL {
public:
    SoupSurfaceGL() = default;
    ~SoupSurfaceGL();
    SoupSurfaceGL(const SoupSurfaceGL&) = delete;
    SoupSurfaceGL& operator=(const SoupSurfaceGL&) = delete;

    void upload(int n, const std::vector<SoupVertex>& vertices);  // N 变了会重建缓冲
    void draw() const;

private:
    void destroy();
    unsigned m_vao = 0, m_vbo = 0, m_ebo = 0;
    int m_n = 0, m_indexCount = 0;
};

}  // namespace box
