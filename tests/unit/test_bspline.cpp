#include <doctest/doctest.h>

#include <cmath>
#include <random>

#include "gfx/bspline.h"

using gfx::KnotVector;

namespace {

double maxAbs(const glm::dvec3& a) { return std::max({std::abs(a.x), std::abs(a.y), std::abs(a.z)}); }

std::vector<glm::dvec3> randomCtrl(int n, uint32_t seed) {
    std::mt19937 g(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<glm::dvec3> c(static_cast<size_t>(n));
    for (auto& p : c) p = {u(g), u(g), u(g)};
    return c;
}

}  // namespace

TEST_CASE("B 样条：基函数非负、单位分解（两种节点向量，0..2 阶导数之和为 1、0、0）") {
    for (const KnotVector& kv : {KnotVector::clamped(7, 3), KnotVector::periodic(8, 3), KnotVector::clamped(4, 3),
                                 KnotVector::clamped(5, 2)}) {
        for (int k = 0; k <= 200; ++k) {
            const double s = kv.isPeriodic() ? std::fmod(k / 200.0, 1.0) : k / 200.0;  // 周期：s = 1 就是 s = 0
            double N[3][4];
            const int span = kv.spanOf(s);
            kv.basis(span, s, N);
            double sum0 = 0, sum1 = 0, sum2 = 0;
            for (int j = 0; j <= kv.degree(); ++j) {
                INFO("p=", kv.degree(), " n=", kv.numCtrl(), " s=", s, " j=", j);
                CHECK(N[0][j] >= -1e-15);
                sum0 += N[0][j];
                sum1 += N[1][j];
                sum2 += N[2][j];
            }
            CHECK(sum0 == doctest::Approx(1.0).epsilon(1e-12));
            CHECK(std::abs(sum1) < 1e-9);
            CHECK(std::abs(sum2) < 1e-9);
        }
    }
}

TEST_CASE("B 样条：夹紧的曲线过首尾控制点、端点切向沿控制多边形") {
    const auto P = randomCtrl(6, 3);
    const KnotVector kv = KnotVector::clamped(6, 3);
    const gfx::CurvePoint a = gfx::evalCurve(kv, P, 0.0), b = gfx::evalCurve(kv, P, 1.0);
    CHECK(maxAbs(a.p - P[0]) < 1e-12);
    CHECK(maxAbs(b.p - P[5]) < 1e-12);
    CHECK(glm::length(glm::normalize(a.d1) - glm::normalize(P[1] - P[0])) < 1e-12);
    CHECK(glm::length(glm::normalize(b.d1) - glm::normalize(P[5] - P[4])) < 1e-12);
}

TEST_CASE("B 样条：均匀三次的一段 = (P₀ + 4P₁ + P₂)/6 起步（周期，教科书矩阵形式）") {
    const auto P = randomCtrl(8, 5);
    const KnotVector kv = KnotVector::periodic(8, 3);
    for (int k = 0; k < 8; ++k) {
        const glm::dvec3 c = gfx::evalCurve(kv, P, kv.spanStart(k), k).p;
        const glm::dvec3 ref = (P[k % 8] + 4.0 * P[(k + 1) % 8] + P[(k + 2) % 8]) / 6.0;
        CHECK(maxAbs(c - ref) < 1e-12);
    }
}

TEST_CASE("B 样条：凸包性质——每个点落在它那段 p + 1 个控制点的包围盒里") {
    const auto P = randomCtrl(9, 11);
    for (const KnotVector& kv : {KnotVector::clamped(9, 3), KnotVector::periodic(9, 3)}) {
        for (int k = 0; k <= 500; ++k) {
            const double s = k / 500.0;
            const int span = kv.spanOf(s);
            const glm::dvec3 c = gfx::evalCurve(kv, P, s).p;
            glm::dvec3 lo(1e9), hi(-1e9);
            for (int j = 0; j <= 3; ++j) {
                lo = glm::min(lo, P[static_cast<size_t>(kv.ctrlIndex(span, j))]);
                hi = glm::max(hi, P[static_cast<size_t>(kv.ctrlIndex(span, j))]);
            }
            CHECK(c.x >= lo.x - 1e-12);
            CHECK(c.y >= lo.y - 1e-12);
            CHECK(c.z >= lo.z - 1e-12);
            CHECK(c.x <= hi.x + 1e-12);
            CHECK(c.y <= hi.y + 1e-12);
            CHECK(c.z <= hi.z + 1e-12);
        }
    }
}

TEST_CASE("B 样条：三次曲线在每个内部节点两侧位置、一阶、二阶导数连续（C²，误差 < 1e-9，A2）") {
    const auto P = randomCtrl(9, 17);
    for (const KnotVector& kv : {KnotVector::clamped(9, 3), KnotVector::periodic(9, 3)}) {
        const int spans = kv.numSpans();
        for (int k = 1; k < spans; ++k) {
            const double s = kv.spanStart(k);
            const gfx::CurvePoint left = gfx::evalCurve(kv, P, s, k - 1), right = gfx::evalCurve(kv, P, s, k);
            CHECK(maxAbs(left.p - right.p) < 1e-9);
            CHECK(maxAbs(left.d1 - right.d1) < 1e-9);
            CHECK(maxAbs(left.d2 - right.d2) < 1e-9);
        }
        if (kv.isPeriodic()) {  // 闭合处：最后一段的末尾 = 第一段的开头
            const gfx::CurvePoint end = gfx::evalCurve(kv, P, 1.0, spans - 1), start = gfx::evalCurve(kv, P, 0.0, 0);
            CHECK(maxAbs(end.p - start.p) < 1e-9);
            CHECK(maxAbs(end.d1 - start.d1) < 1e-9);
            CHECK(maxAbs(end.d2 - start.d2) < 1e-9);
        }
    }
}

TEST_CASE("B 样条：解析导数和中心差分一致（曲线）") {
    const auto P = randomCtrl(7, 23);
    const KnotVector kv = KnotVector::clamped(7, 3);
    const double h = 1e-5;
    for (double s : {0.13, 0.37, 0.61, 0.88}) {
        const gfx::CurvePoint c = gfx::evalCurve(kv, P, s);
        const glm::dvec3 d1 = (gfx::evalCurve(kv, P, s + h).p - gfx::evalCurve(kv, P, s - h).p) / (2 * h);
        const glm::dvec3 d2 =
            (gfx::evalCurve(kv, P, s + h).p - 2.0 * c.p + gfx::evalCurve(kv, P, s - h).p) / (h * h);
        CHECK(maxAbs(c.d1 - d1) < 1e-6);
        CHECK(maxAbs(c.d2 - d2) < 1e-3);
    }
}

TEST_CASE("B 样条曲面：偏导和法线（∂S/∂u × ∂S/∂v）与数值差分一致；两个方向的节点处 C²") {
    const int nu = 8, nv = 5;
    const auto P = randomCtrl(nu * nv, 29);
    const KnotVector ku = KnotVector::periodic(nu, 3), kv = KnotVector::clamped(nv, 3);
    const double h = 1e-6;
    for (double u : {0.05, 0.3, 0.71}) {
        for (double v : {0.2, 0.5, 0.9}) {
            const gfx::SurfacePoint s = gfx::evalSurface(ku, kv, P, u, v);
            const glm::dvec3 su = (gfx::evalSurface(ku, kv, P, u + h, v).p - gfx::evalSurface(ku, kv, P, u - h, v).p) / (2 * h);
            const glm::dvec3 sv = (gfx::evalSurface(ku, kv, P, u, v + h).p - gfx::evalSurface(ku, kv, P, u, v - h).p) / (2 * h);
            CHECK(maxAbs(s.su - su) < 1e-6);
            CHECK(maxAbs(s.sv - sv) < 1e-6);
            const glm::dvec3 nNum = glm::normalize(glm::cross(su, sv));
            const double angle = std::acos(std::clamp(glm::dot(nNum, s.normal()), -1.0, 1.0));
            CHECK(glm::degrees(angle) < 0.1);
        }
    }
    // v 方向的内部节点（clamped 5 个控制点 → 两段，节点在 v = 0.5）
    for (double u : {0.1, 0.45, 0.8}) {
        const gfx::SurfacePoint a = gfx::evalSurface(ku, kv, P, u, 0.5, -1, 0), b = gfx::evalSurface(ku, kv, P, u, 0.5, -1, 1);
        CHECK(maxAbs(a.p - b.p) < 1e-9);
        CHECK(maxAbs(a.sv - b.sv) < 1e-9);
        CHECK(maxAbs(a.svv - b.svv) < 1e-9);
    }
    // u 方向的节点
    for (int k = 1; k < nu; ++k) {
        const double u = ku.spanStart(k);
        const gfx::SurfacePoint a = gfx::evalSurface(ku, kv, P, u, 0.3, k - 1), b = gfx::evalSurface(ku, kv, P, u, 0.3, k);
        CHECK(maxAbs(a.p - b.p) < 1e-9);
        CHECK(maxAbs(a.su - b.su) < 1e-9);
        CHECK(maxAbs(a.suu - b.suu) < 1e-9);
    }
}
