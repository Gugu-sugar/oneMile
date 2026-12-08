#include "gfx/bspline.h"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace gfx {

KnotVector KnotVector::clamped(int numCtrl, int degree) {
    assert(degree >= 1 && degree <= 3 && numCtrl >= degree + 1);
    KnotVector k;
    k.m_p = degree;
    k.m_n = numCtrl;
    k.m_periodic = false;
    // 节点个数 = 控制点数 + 次数 + 1：前后各 p + 1 个重复，中间 numCtrl − p − 1 个均匀的内部节点
    const int inner = numCtrl - degree;  // 段数
    for (int i = 0; i <= degree; ++i) k.m_t.push_back(0.0);
    for (int i = 1; i < inner; ++i) k.m_t.push_back(static_cast<double>(i));
    for (int i = 0; i <= degree; ++i) k.m_t.push_back(static_cast<double>(inner));
    k.m_t0 = 0.0;
    k.m_t1 = static_cast<double>(inner);
    k.m_spanLo = degree;
    k.m_spanHi = degree + inner - 1;
    return k;
}

KnotVector KnotVector::periodic(int numCtrl, int degree) {
    assert(degree >= 1 && degree <= 3 && numCtrl >= degree + 1);
    KnotVector k;
    k.m_p = degree;
    k.m_n = numCtrl;
    k.m_periodic = true;
    // 把控制点首尾绕回 p 个（P₀..Pₙ₋₁, P₀..Pₚ₋₁），节点 0, 1, …, n + 2p 等距（不重复）。
    // 参数域 [p, n + p]：正好 n 段，第 n 段末尾和第 0 段开头用的是同一组控制点 → 闭合且 C²
    const int total = numCtrl + 2 * degree + 1;
    for (int i = 0; i < total; ++i) k.m_t.push_back(static_cast<double>(i));
    k.m_t0 = static_cast<double>(degree);
    k.m_t1 = static_cast<double>(numCtrl + degree);
    k.m_spanLo = degree;
    k.m_spanHi = numCtrl + degree - 1;
    return k;
}

double KnotVector::spanStart(int k) const {
    return (m_t[static_cast<size_t>(m_spanLo + k)] - m_t0) / (m_t1 - m_t0);
}

int KnotVector::spanOf(double s) const {
    if (m_periodic) {
        s -= std::floor(s);
    } else {
        s = std::clamp(s, 0.0, 1.0);
    }
    const double t = m_t0 + s * (m_t1 - m_t0);
    // 均匀节点：直接算出在哪一段（夹紧时最后一个点 s = 1 归到最后一段）
    const int k = static_cast<int>(std::floor(t - m_t0));
    return std::clamp(k, 0, numSpans() - 1);
}

int KnotVector::ctrlIndex(int span, int j) const {
    const int i = span + m_spanLo - m_p + j;  // 节点区间 k 上非零的是 N_{k−p} … N_k
    return m_periodic ? i % m_n : i;
}

// Piegl & Tiller《The NURBS Book》算法 A2.3（DersBasisFuns）：一次算出 p + 1 个基函数和它们的 0..2 阶导数。
// ndu 是 Cox–de Boor 三角表：对角线以下存基函数，以上存节点差（递推里的分母）。
void KnotVector::basis(int span, double s, double ders[3][4]) const {
    const int p = m_p;
    const int k = span + m_spanLo;  // 节点区间下标
    const double t = m_t0 + s * (m_t1 - m_t0);
    double ndu[4][4] = {};
    double left[4] = {}, right[4] = {};
    ndu[0][0] = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[j] = t - m_t[static_cast<size_t>(k + 1 - j)];
        right[j] = m_t[static_cast<size_t>(k + j)] - t;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            ndu[j][r] = right[r + 1] + left[j - r];  // 下三角：节点差
            const double temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;  // 上三角：基函数
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    for (int j = 0; j <= p; ++j) ders[0][j] = ndu[j][p];
    for (int d = 1; d <= 2; ++d)
        for (int j = 0; j <= p; ++j) ders[d][j] = 0.0;
    // 导数：对每个基函数 r，用 Nᵢ,ₚ' = p·(Nᵢ,ₚ₋₁/(tᵢ₊ₚ − tᵢ) − Nᵢ₊₁,ₚ₋₁/(tᵢ₊ₚ₊₁ − tᵢ₊₁)) 往下递推
    double a[2][4];
    for (int r = 0; r <= p; ++r) {
        int s1 = 0, s2 = 1;
        a[0][0] = 1.0;
        for (int d = 1; d <= std::min(2, p); ++d) {
            double dd = 0.0;
            const int rk = r - d, pk = p - d;
            if (r >= d) {
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                dd = a[s2][0] * ndu[rk][pk];
            }
            const int j1 = rk >= -1 ? 1 : -rk;
            const int j2 = r - 1 <= pk ? d - 1 : p - r;
            for (int j = j1; j <= j2; ++j) {
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][rk + j];
                dd += a[s2][j] * ndu[rk + j][pk];
            }
            if (r <= pk) {
                a[s2][d] = -a[s1][d - 1] / ndu[pk + 1][r];
                dd += a[s2][d] * ndu[r][pk];
            }
            ders[d][r] = dd;
            std::swap(s1, s2);
        }
    }
    // 乘上 p!/(p−d)!，再换成对 s 的导数：dt/ds = t1 − t0
    const double scale = m_t1 - m_t0;
    for (int j = 0; j <= p; ++j) {
        ders[1][j] *= p * scale;
        ders[2][j] *= p * (p - 1) * scale * scale;
    }
}

CurvePoint evalCurve(const KnotVector& kv, const std::vector<glm::dvec3>& ctrl, double s, int span) {
    if (span < 0) {  // 自动找段时周期参数先取模；给了段号就按原样算那一段的多项式（可以在段外）
        span = kv.spanOf(s);
        s = kv.isPeriodic() ? s - std::floor(s) : std::clamp(s, 0.0, 1.0);
    }
    double N[3][4];
    kv.basis(span, s, N);
    CurvePoint c;
    for (int j = 0; j <= kv.degree(); ++j) {
        const glm::dvec3& P = ctrl[static_cast<size_t>(kv.ctrlIndex(span, j))];
        c.p += N[0][j] * P;
        c.d1 += N[1][j] * P;
        c.d2 += N[2][j] * P;
    }
    return c;
}

glm::dvec3 SurfacePoint::normal() const {
    const glm::dvec3 n = glm::cross(su, sv);
    const double len = glm::length(n);
    return len > 1e-300 ? n / len : glm::dvec3(0.0);
}

SurfacePoint evalSurface(const KnotVector& ku, const KnotVector& kv, const std::vector<glm::dvec3>& ctrl, double u,
                         double v, int spanU, int spanV) {
    if (spanU < 0) {
        spanU = ku.spanOf(u);
        u = ku.isPeriodic() ? u - std::floor(u) : std::clamp(u, 0.0, 1.0);
    }
    if (spanV < 0) {
        spanV = kv.spanOf(v);
        v = kv.isPeriodic() ? v - std::floor(v) : std::clamp(v, 0.0, 1.0);
    }
    double Nu[3][4], Nv[3][4];
    ku.basis(spanU, u, Nu);
    kv.basis(spanV, v, Nv);
    const int nu = ku.numCtrl();
    SurfacePoint sp;
    for (int b = 0; b <= kv.degree(); ++b) {
        const int j = kv.ctrlIndex(spanV, b);
        for (int a = 0; a <= ku.degree(); ++a) {
            const int i = ku.ctrlIndex(spanU, a);
            const glm::dvec3& P = ctrl[static_cast<size_t>(j * nu + i)];
            sp.p += Nu[0][a] * Nv[0][b] * P;
            sp.su += Nu[1][a] * Nv[0][b] * P;
            sp.sv += Nu[0][a] * Nv[1][b] * P;
            sp.suu += Nu[2][a] * Nv[0][b] * P;
            sp.suv += Nu[1][a] * Nv[1][b] * P;
            sp.svv += Nu[0][a] * Nv[2][b] * P;
        }
    }
    return sp;
}

}  // namespace gfx
