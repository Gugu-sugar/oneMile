// T018 A5：层级模型（矩阵连乘）、关键帧插值、骑手的 IK 关键帧和撑地伸腿
#include <doctest/doctest.h>

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "game/rider_rig.h"
#include "gfx/hier.h"

using namespace gfx::hier;

namespace {
constexpr float kPi = 3.14159265358979f;
bool near3(const glm::vec3& a, const glm::vec3& b, float eps) { return glm::length(a - b) < eps; }
}  // namespace

TEST_CASE("层级模型：三层零件树的世界矩阵 = 父 × 局部（手算）") {
    // root = T(1,0,0)
    // A：t = (0,1,0)，绕 y 转 90°     → 原点 (1,1,0)
    // B：t = (1,0,0)（A 坐标系里），绕 x 转 90° → 原点 = (1,1,0) + Ry90·(1,0,0) = (1,1,0) + (0,0,−1) = (1,1,−1)
    // C：t = (0,2,0)（B 坐标系里）   → 原点 = (1,1,−1) + Ry90·Rx90·(0,2,0) = (1,1,−1) + Ry90·(0,0,2) = (3,1,−1)
    Rig rig;
    const int a = rig.add("A", -1, {0, 1, 0});
    const int b = rig.add("B", a, {1, 0, 0});
    const int c = rig.add("C", b, {0, 2, 0});
    std::vector<glm::vec3> e(3, glm::vec3(0.0f));
    e[static_cast<size_t>(a)].y = kPi / 2;
    e[static_cast<size_t>(b)].x = kPi / 2;
    std::vector<glm::mat4> w;
    rig.world(glm::translate(glm::mat4(1.0f), glm::vec3(1, 0, 0)), e, w);
    CHECK(near3(glm::vec3(w[0][3]), {1, 1, 0}, 1e-5f));
    CHECK(near3(glm::vec3(w[1][3]), {1, 1, -1}, 1e-5f));
    CHECK(near3(glm::vec3(w[2][3]), {3, 1, -1}, 1e-5f));
    // 世界矩阵确实等于逐层连乘
    const glm::mat4 manual = glm::translate(glm::mat4(1.0f), glm::vec3(1, 0, 0)) * localMatrix({0, 1, 0}, e[0]) *
                             localMatrix({1, 0, 0}, e[1]) * localMatrix({0, 2, 0}, e[2]);
    for (int i = 0; i < 4; ++i) CHECK(near3(glm::vec3(w[2][i]), glm::vec3(manual[i]), 1e-6f));
    // 只转父节点 A，子孙节点都跟着动（这就是「层级」）
    e[static_cast<size_t>(a)].y = 0.0f;
    rig.world(glm::translate(glm::mat4(1.0f), glm::vec3(1, 0, 0)), e, w);
    CHECK(near3(glm::vec3(w[2][3]), {2, 1, 2}, 1e-5f));  // (1,1,0) + (1,0,0) + Rx90·(0,2,0) = (2,1,2)
    CHECK(rig.find("C") == c);
    CHECK(rig.find("nope") == -1);
}

TEST_CASE("关键帧：关键帧上取样等于关键帧值；等间距时中点等于课本的 Catmull-Rom 公式") {
    // 0, 1, 4, 9（= t²）：Catmull-Rom 对二次函数是精确的，1.5 处 = 2.25
    const Track tr({{0, 0}, {1, 1}, {2, 4}, {3, 9}});
    for (const Key& k : tr.keys()) CHECK(tr.sample(k.t) == doctest::Approx(k.v));
    CHECK(tr.sample(1.5f) == doctest::Approx(catmullRom(0, 1, 4, 9, 0.5f)));
    CHECK(tr.sample(1.5f) == doctest::Approx(2.25f));
    CHECK(tr.sample(1.25f) == doctest::Approx(catmullRom(0, 1, 4, 9, 0.25f)));
    // 首尾之外取端点值
    CHECK(tr.sample(-5.0f) == doctest::Approx(0.0f));
    CHECK(tr.sample(10.0f) == doctest::Approx(9.0f));
    // 非等间距：关键帧上仍然精确
    const Track nu({{0, 1}, {0.3f, -2}, {1.7f, 5}, {2.0f, 0}});
    for (const Key& k : nu.keys()) CHECK(nu.sample(k.t) == doctest::Approx(k.v));
}

TEST_CASE("关键帧：循环轨道首尾相接、按周期重复；线性轨道不超调") {
    const Track lp({{0, 0}, {90, 1}, {180, 0}, {270, -1}}, true, 360.0f);
    for (float t : {0.0f, 10.0f, 135.0f, 300.0f, 359.0f}) {
        CHECK(lp.sample(t + 360.0f) == doctest::Approx(lp.sample(t)).epsilon(1e-4));
        CHECK(lp.sample(t - 720.0f) == doctest::Approx(lp.sample(t)).epsilon(1e-4));
    }
    for (const Key& k : lp.keys()) CHECK(lp.sample(k.t) == doctest::Approx(k.v));
    // 接缝处连续：最后一段走到 360° 回到第一帧的值
    CHECK(lp.sample(359.999f) == doctest::Approx(0.0f).epsilon(1e-3));
    // 等间距循环 ⇒ 等于等间距 Catmull-Rom（270° 和 360° 之间，邻居是 180° 和 450° = 90°）
    CHECK(lp.sample(315.0f) == doctest::Approx(catmullRom(0, -1, 0, 1, 0.5f)));

    const Track lin({{0, 0}, {1, 1}, {2, 1}, {3, 0}}, false, 0.0f, true);
    CHECK(lin.sample(0.5f) == doctest::Approx(0.5f));
    CHECK(lin.sample(1.5f) == doctest::Approx(1.0f));
    for (float t = 0.0f; t <= 3.0f; t += 0.05f) CHECK(lin.sample(t) <= 1.0f + 1e-6f);
}

TEST_CASE("片段：两条腿共用一组轨道、差半圈；通道的值加在静止姿势上") {
    Clip clip;
    clip.tracks = {Track({{0, 0}, {180, 1}}, true, 360.0f)};
    clip.channels = {Channel{0, 0, 0, 0.0f}, Channel{1, 0, 0, 180.0f}, Channel{2, 2, 0, 0.0f, -1.0f}};
    std::vector<glm::vec3> e(3, glm::vec3(0.5f));
    clip.apply(0.0f, e);
    CHECK(e[0].x == doctest::Approx(0.5f));
    CHECK(e[1].x == doctest::Approx(1.5f));  // 差半圈：取的是 180° 的值
    CHECK(e[2].z == doctest::Approx(0.5f));
    clip.apply(180.0f, e);
    CHECK(e[0].x == doctest::Approx(1.5f));
    CHECK(e[2].z == doctest::Approx(-0.5f));  // scale = −1
}

TEST_CASE("骑手：两段式 IK 解出的关键帧让脚踝落在踏板圆上；关键帧之间误差很小") {
    const game::RiderRig rig;
    std::vector<glm::vec3> e;
    // 关键帧处（每 45°）：脚踝和踏板目标重合
    for (int j = 0; j < 8; ++j) {
        const float deg = 45.0f * static_cast<float>(j);
        rig.poseNpc(deg, 0.0f, 0.0f, e);
        CHECK(near3(rig.ankle(e, -1), rig.pedalTarget(deg, -1), 1e-4f));
        CHECK(near3(rig.ankle(e, +1), rig.pedalTarget(deg, +1), 1e-4f));  // 右腿差 180°，同样落在踏板上
    }
    // 两个关键帧之间是插值，不是 IK，脚踝会稍微离开踏板圆：每 1° 查一遍，最大偏差不超过 1.5 cm
    float worst = 0.0f;
    for (int d = 0; d < 360; ++d) {
        rig.poseNpc(static_cast<float>(d), 0.0f, 0.0f, e);
        worst = std::max(worst, glm::length(rig.ankle(e, -1) - rig.pedalTarget(static_cast<float>(d), -1)));
    }
    MESSAGE("蹬车：关键帧之间脚踝离踏板圆的最大偏差 ", worst * 100.0f, " cm");
    CHECK(worst < 0.015f);
    // 踏板转角只由骑过的距离决定：转一整圈回到同一个姿势
    std::vector<glm::vec3> e2;
    rig.poseNpc(37.0f, 0.0f, 0.0f, e);
    rig.poseNpc(37.0f + 360.0f, 0.0f, 0.0f, e2);
    CHECK(near3(rig.ankle(e, -1), rig.ankle(e2, -1), 1e-4f));
}

TEST_CASE("骑手：IK 手算（腿伸直向下、够不着时伸直指向目标）") {
    float a = 1, k = 1;
    game::RiderRig::solveLeg(-0.8f, 0.0f, 0.4f, 0.4f, a, k);  // 正好够到：伸直、竖直
    CHECK(std::abs(a) < 0.02f);
    CHECK(std::abs(k) < 0.04f);
    game::RiderRig::solveLeg(0.0f, -2.0f, 0.4f, 0.4f, a, k);  // 正前方 2 m 够不着：伸直往前（a = 90°）
    CHECK(a == doctest::Approx(kPi / 2).epsilon(0.02));
    CHECK(std::abs(k) < 0.04f);
    // 3-4-5 三角形：大腿 0.3、小腿 0.4、目标在正下方 0.5 → 膝盖内角 90°，k = −90°
    game::RiderRig::solveLeg(-0.5f, 0.0f, 0.3f, 0.4f, a, k);
    CHECK(k == doctest::Approx(-kPi / 2).epsilon(1e-4));
    CHECK(a == doctest::Approx(std::acos(0.6f)).epsilon(1e-4));  // cos β = 0.3 / 0.5
}

TEST_CASE("骑手：撑地伸腿的权重轨道和腿的方向") {
    const float T = 1.5f;
    CHECK(game::RiderRig::footWeight(0.0f, T) == doctest::Approx(0.0f));
    CHECK(game::RiderRig::footWeight(0.1f, T) == doctest::Approx(0.5f));  // 线性 0.5 过 smoothstep 还是 0.5
    CHECK(game::RiderRig::footWeight(0.2f, T) == doctest::Approx(1.0f));
    CHECK(game::RiderRig::footWeight(1.0f, T) == doctest::Approx(1.0f));
    CHECK(game::RiderRig::footWeight(T, T) == doctest::Approx(0.0f));
    float prev = -1.0f;
    for (float t = 0.0f; t <= 0.2f; t += 0.01f) {
        const float w = game::RiderRig::footWeight(t, T);
        CHECK(w >= prev - 1e-6f);  // 伸出阶段单调
        prev = w;
    }
    // 车向左倒 30°，伸左腿：伸直后从髋到脚踝的方向（世界）= 竖直向下、往左偏 15°
    const game::RiderRig rig;
    const float lean = 30.0f * kPi / 180.0f;
    // 车身朝向：航向 0，绕车头方向（z 轴）转 lean。正倾角 = 向左倒：车身的 +y 往 −x 倒
    const glm::mat3 R = glm::mat3(glm::rotate(glm::mat4(1.0f), lean, glm::vec3(0, 0, 1)));
    CHECK((R * glm::vec3(0, 1, 0)).x < 0.0f);
    const glm::vec3 dir = game::RiderRig::legDirection(R, -1, 15.0f);
    std::vector<glm::vec3> e;
    rig.posePlayer(0.0f, 1.0f, -1, dir, e);
    std::vector<glm::mat4> w;
    rig.rig().world(glm::mat4(R), e, w);
    const glm::vec3 hip(w[static_cast<size_t>(rig.rig().find("thigh_L"))][3]);
    const glm::vec3 ank(w[static_cast<size_t>(rig.rig().find("foot_L"))][3]);
    const glm::vec3 legW = glm::normalize(ank - hip);
    const float o = 15.0f * kPi / 180.0f;
    CHECK(near3(legW, glm::vec3(-std::sin(o), -std::cos(o), 0.0f), 1e-4f));
    // 不伸腿时两条腿一样（踩在踏板上）
    rig.posePlayer(0.0f, 0.0f, -1, dir, e);
    const glm::vec3 l = rig.ankle(e, -1), r = rig.ankle(e, +1);
    CHECK(l.x == doctest::Approx(-r.x));
    CHECK(l.y == doctest::Approx(r.y));
}

TEST_CASE("骑手：低多边形圆柱的法线朝外、三角形朝外绕") {
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    game::cylinderData(12, v, idx);
    CHECK(idx.size() == static_cast<size_t>(12 * 6 + 2 * 12 * 3));
    for (size_t t = 0; t < idx.size(); t += 3) {
        const glm::vec3 a = v[idx[t]].pos, b = v[idx[t + 1]].pos, c = v[idx[t + 2]].pos;
        const glm::vec3 n = glm::cross(b - a, c - a);
        const glm::vec3 centroid = (a + b + c) / 3.0f;
        CHECK(glm::dot(n, centroid) > 0.0f);                  // 逆时针（从外面看）
        CHECK(glm::dot(v[idx[t]].normal, centroid) > 0.0f);  // 法线朝外
    }
}
