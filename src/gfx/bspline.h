#pragma once
#include <vector>

#include <glm/glm.hpp>

namespace gfx {

// B 样条曲线和张量积曲面（T024）。纯数学、无 GL，可以单元测试。算法说明见 docs/algorithms/bspline-containers.md。
//
// 一条 p 次 B 样条曲线：C(t) = Σᵢ Nᵢ,ₚ(t)·Pᵢ。基函数 Nᵢ,ₚ 由节点向量 t₀ ≤ t₁ ≤ … 用 Cox–de Boor 递推定义：
//   Nᵢ,₀(t) = 1（tᵢ ≤ t < tᵢ₊₁），否则 0
//   Nᵢ,ₚ(t) = (t − tᵢ)/(tᵢ₊ₚ − tᵢ)·Nᵢ,ₚ₋₁(t) + (tᵢ₊ₚ₊₁ − t)/(tᵢ₊ₚ₊₁ − tᵢ₊₁)·Nᵢ₊₁,ₚ₋₁(t)
// 任意 t 处只有 p + 1 个基函数非零（局部性：挪一个控制点只影响附近一小段），它们非负、加起来等于 1
// （单位分解 → 曲线落在这 p + 1 个控制点的凸包里）。节点都不重复时，三次曲线在节点处 C² 连续。
//
// 两种节点向量，参数都归一化到 s ∈ [0, 1]：
//   夹紧（clamped / open uniform）：两头各重复 p + 1 次、中间均匀。曲线正好从第一个控制点出发、停在最后一个，
//       端点处和控制多边形相切。薯条桶沿高度方向、旋转体的剖面用它：桶底、桶沿就在控制点给的位置上。
//   周期（periodic uniform）：节点等距、控制点首尾绕回来用（Pₙ = P₀ …）。曲线是闭合的，接口处也是 C²。
//       薯条桶绕一圈的方向用它。
class KnotVector {
public:
    static KnotVector clamped(int numCtrl, int degree);   // numCtrl ≥ degree + 1
    static KnotVector periodic(int numCtrl, int degree);  // numCtrl ≥ degree + 1；闭合，控制点不用重复写

    int degree() const { return m_p; }
    int numCtrl() const { return m_n; }   // 用户给的控制点个数
    bool isPeriodic() const { return m_periodic; }
    const std::vector<double>& knots() const { return m_t; }
    int numSpans() const { return m_spanHi - m_spanLo + 1; }  // 参数域里有几段多项式
    // 第 k 段（0 ≤ k < numSpans）在 s 上的起点；numSpans() 时是 1
    double spanStart(int k) const;

    // s ∈ [0, 1] 落在哪一段（周期时 s 先取模），返回 0..numSpans()−1
    int spanOf(double s) const;
    // 第 k 段的多项式在 s 处的 p + 1 个基函数值及其对 s 的一、二阶导数（ders[阶][j]，j = 0..p），
    // 对应控制点下标 ctrlIndex(k, j)。s 可以取在这一段的端点上，甚至段外：算的是这一段的多项式本身
    // （单元测试就是这样比较节点两侧的连续性的）。p ≤ 3
    void basis(int span, double s, double ders[3][4]) const;
    int ctrlIndex(int span, int j) const;

private:
    int m_p = 3, m_n = 0;
    bool m_periodic = false;
    std::vector<double> m_t;     // 节点（在 t 域里）
    double m_t0 = 0.0, m_t1 = 1.0;  // 参数域 [t0, t1] ↔ s ∈ [0, 1]
    int m_spanLo = 0, m_spanHi = 0; // 参数域里的节点区间下标（区间 [t_k, t_{k+1})）
};

struct CurvePoint {
    glm::dvec3 p{0.0}, d1{0.0}, d2{0.0};  // 位置、对 s 的一阶、二阶导数
};
// 曲线求值。span < 0 时按 s 自动找段；给了 span 就用那一段的多项式
CurvePoint evalCurve(const KnotVector& kv, const std::vector<glm::dvec3>& ctrl, double s, int span = -1);

struct SurfacePoint {
    glm::dvec3 p{0.0};
    glm::dvec3 su{0.0}, sv{0.0};              // ∂S/∂u、∂S/∂v
    glm::dvec3 suu{0.0}, suv{0.0}, svv{0.0};  // 二阶偏导
    // 法线 = ∂S/∂u × ∂S/∂v（单位化；退化时返回 0 向量）
    glm::dvec3 normal() const;
};
// 张量积曲面 S(u, v) = Σᵢ Σⱼ Nᵢ(u)·Nⱼ(v)·Pᵢⱼ。ctrl 按行存：ctrl[j·nu + i]，i 沿 u、j 沿 v
SurfacePoint evalSurface(const KnotVector& ku, const KnotVector& kv, const std::vector<glm::dvec3>& ctrl, double u,
                         double v, int spanU = -1, int spanV = -1);

}  // namespace gfx
