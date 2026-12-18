// T018 A6：LOD 选档（迟滞）、骑手三档的零件数和三角形数、各档外形差不多
#include <doctest/doctest.h>

#include <algorithm>
#include <vector>

#include "game/rider_rig.h"
#include "game/character_mesh.h"
#include "game/swarm_fx.h"
#include "gfx/dreamcar/dream_car.h"
#include "gfx/lod.h"

namespace {
constexpr float kEdges[3] = {25.0f, 60.0f, 120.0f};

// 某一档的零件在静止姿势下的包围盒（车身坐标系；每个零件取单位立方体 8 个角变换后的点）
void partsBounds(const game::RiderRig& rig, unsigned mask, glm::vec3& lo, glm::vec3& hi) {
    std::vector<glm::vec3> euler;
    rig.poseStatic(0.0f, euler);
    lo = glm::vec3(1e9f);
    hi = glm::vec3(-1e9f);
    rig.emit(glm::mat4(1.0f), euler, mask, [&](game::RigMesh, const glm::mat4& m, int) {
        for (int k = 0; k < 8; ++k) {
            const glm::vec4 p = m * glm::vec4((k & 1) ? 0.5f : -0.5f, (k & 2) ? 0.5f : -0.5f, (k & 4) ? 0.5f : -0.5f, 1.0f);
            lo = glm::min(lo, glm::vec3(p));
            hi = glm::max(hi, glm::vec3(p));
        }
    });
}
}  // namespace

TEST_CASE("LOD 选档：新出现的物体按距离直接选；门槛上算远的一档") {
    CHECK(gfx::pickLod(-1, 0.0f, kEdges, 3, 0.1f) == 0);
    CHECK(gfx::pickLod(-1, 24.9f, kEdges, 3, 0.1f) == 0);
    CHECK(gfx::pickLod(-1, 25.0f, kEdges, 3, 0.1f) == 1);
    CHECK(gfx::pickLod(-1, 59.0f, kEdges, 3, 0.1f) == 1);
    CHECK(gfx::pickLod(-1, 60.0f, kEdges, 3, 0.1f) == 2);
    CHECK(gfx::pickLod(-1, 119.0f, kEdges, 3, 0.1f) == 2);
    CHECK(gfx::pickLod(-1, 130.0f, kEdges, 3, 0.1f) == 3);  // 不画
}

TEST_CASE("LOD 选档：迟滞——死区 [门槛 × 0.9, 门槛 × 1.1] 里保持原档") {
    // 近档往外：25 × 1.1 = 27.5 才换
    CHECK(gfx::pickLod(0, 27.4f, kEdges, 3, 0.1f) == 0);
    CHECK(gfx::pickLod(0, 27.6f, kEdges, 3, 0.1f) == 1);
    // 中档往里：25 × 0.9 = 22.5 才换
    CHECK(gfx::pickLod(1, 22.6f, kEdges, 3, 0.1f) == 1);
    CHECK(gfx::pickLod(1, 22.4f, kEdges, 3, 0.1f) == 0);
    // 远档 ↔ 不画：120 × 1.1 = 132、120 × 0.9 = 108
    CHECK(gfx::pickLod(2, 131.0f, kEdges, 3, 0.1f) == 2);
    CHECK(gfx::pickLod(2, 133.0f, kEdges, 3, 0.1f) == 3);
    CHECK(gfx::pickLod(3, 110.0f, kEdges, 3, 0.1f) == 3);
    CHECK(gfx::pickLod(3, 107.0f, kEdges, 3, 0.1f) == 2);
    // 距离一下变很多时连跳几档
    CHECK(gfx::pickLod(0, 200.0f, kEdges, 3, 0.1f) == 3);
    CHECK(gfx::pickLod(3, 5.0f, kEdges, 3, 0.1f) == 0);
    // 迟滞 0：和直接按距离选一样
    for (float d = 0.0f; d < 150.0f; d += 0.37f)
        for (int prev = 0; prev <= 3; ++prev) CHECK(gfx::pickLod(prev, d, kEdges, 3, 0.0f) == gfx::pickLod(-1, d, kEdges, 3, 0.0f));
}

TEST_CASE("LOD 选档：停在门槛附近抖动时不来回换（迟滞的目的）") {
    // 骑手停在离相机 25 m 左右，距离每帧在 24.0 ↔ 26.0 之间抖（±1 m，比死区 ±2.5 m 小）
    int lvl = -1, switches = 0, first = -1;
    for (int f = 0; f < 600; ++f) {
        const float d = (f % 2 == 0) ? 24.0f : 26.0f;
        const int n = gfx::pickLod(lvl, d, kEdges, 3, 0.1f);
        if (lvl >= 0 && n != lvl) ++switches;
        if (first < 0) first = n;
        lvl = n;
    }
    CHECK(first == 0);
    CHECK(switches == 0);
    // 对照：没有迟滞时每帧都换
    lvl = -1;
    switches = 0;
    for (int f = 0; f < 600; ++f) {
        const int n = gfx::pickLod(lvl, (f % 2 == 0) ? 24.0f : 26.0f, kEdges, 3, 0.0f);
        if (lvl >= 0 && n != lvl) ++switches;
        lvl = n;
    }
    CHECK(switches == 599);
}

TEST_CASE("LOD 选档：从 0 m 走到 150 m 再走回来，每道门槛往外在 ×1.1 处换、往里在 ×0.9 处换") {
    std::vector<float> outAt, inAt;
    int lvl = gfx::pickLod(-1, 0.0f, kEdges, 3, 0.1f);
    for (int i = 1; i <= 1500; ++i) {
        const float d = 0.1f * static_cast<float>(i);
        const int n = gfx::pickLod(lvl, d, kEdges, 3, 0.1f);
        if (n != lvl) outAt.push_back(d);
        lvl = n;
    }
    for (int i = 1499; i >= 0; --i) {
        const float d = 0.1f * static_cast<float>(i);
        const int n = gfx::pickLod(lvl, d, kEdges, 3, 0.1f);
        if (n != lvl) inAt.push_back(d);
        lvl = n;
    }
    REQUIRE(outAt.size() == 3);
    REQUIRE(inAt.size() == 3);
    CHECK(outAt[0] == doctest::Approx(27.6).epsilon(0.005));   // 第一个 > 27.5 的取样点
    CHECK(outAt[1] == doctest::Approx(66.1).epsilon(0.005));
    CHECK(outAt[2] == doctest::Approx(132.1).epsilon(0.005));
    CHECK(inAt[0] == doctest::Approx(107.9).epsilon(0.005));   // 第一个 < 108 的取样点
    CHECK(inAt[1] == doctest::Approx(53.9).epsilon(0.005));
    CHECK(inAt[2] == doctest::Approx(22.4).epsilon(0.005));
    CHECK(lvl == 0);
}

TEST_CASE("骑手 LOD：三档的零件数、三角形数（手算），三角形数和网格数据一致") {
    const game::SwarmRenderer sr;  // 不建 GL 资源（第一次 draw 才建）
    CHECK(sr.partsPerRider(0) == 43);
    CHECK(sr.partsPerRider(1) == 7);
    CHECK(sr.partsPerRider(2) == 2);
    // 网格：立方体 12 个三角形；n 边形圆柱 = 侧面 2n + 两个端面各 n = 4n
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    gfx::Mesh::cubeData(v, idx);
    CHECK(idx.size() / 3 == 12);
    game::cylinderData(12, v, idx);
    CHECK(idx.size() / 3 == 48);
    game::cylinderData(6, v, idx);
    CHECK(idx.size() / 3 == 24);
    // 近档：2 个 12 边形车轮 + 18 个立方体 + 23 个圆肩体；中档：2 个 6 边形车轮 + 5 个立方体 = 48 + 60 = 108；远档 24
    CHECK(sr.trianglesPerRider(0) == 2 * 48 + 18 * 12 + 23 * 64);
    CHECK(sr.trianglesPerRider(0) <= 2000);
    const auto& body = game::roundedBody();
    REQUIRE(body.indices.size() == 3*64);
    for (auto i : body.indices) REQUIRE(i < body.vertices.size());
    for (size_t j = 0; j < body.indices.size(); j += 3) {
        const auto& a = body.vertices[body.indices[j]];
        const auto& b = body.vertices[body.indices[j+1]];
        const auto& c = body.vertices[body.indices[j+2]];
        CHECK(glm::length(a.normal) == doctest::Approx(1.f));
        CHECK(glm::dot(glm::cross(b.pos-a.pos,c.pos-a.pos),a.normal+b.normal+c.normal) > 0);
    }
    CHECK(sr.trianglesPerRider(1) == 2 * 24 + 5 * 12);
    CHECK(sr.trianglesPerRider(2) == 2 * 12);
    MESSAGE("每人三角形：近 ", sr.trianglesPerRider(0), "  中 ", sr.trianglesPerRider(1), "  远 ", sr.trianglesPerRider(2));
}

TEST_CASE("骑手 LOD：三档的外形差不多（静止姿势的包围盒高度、长度相差 < 12 cm）") {
    const game::RiderRig rig;
    glm::vec3 lo[3], hi[3];
    partsBounds(rig, game::RiderRig::kNpc, lo[0], hi[0]);
    partsBounds(rig, game::RiderRig::kMid, lo[1], hi[1]);
    partsBounds(rig, game::RiderRig::kFar, lo[2], hi[2]);
    for (int l = 1; l < 3; ++l) {
        INFO("档 ", l, "：y ", lo[l].y, "…", hi[l].y, "（近档 ", lo[0].y, "…", hi[0].y, "），z ", lo[l].z, "…", hi[l].z,
             "（近档 ", lo[0].z, "…", hi[0].z, "）");
        CHECK(std::abs(lo[l].y - lo[0].y) < 0.12f);
        CHECK(std::abs(hi[l].y - hi[0].y) < 0.12f);
        CHECK(std::abs(lo[l].z - lo[0].z) < 0.12f);
        CHECK(std::abs(hi[l].z - hi[0].z) < 0.12f);
    }
}

TEST_CASE("汽车 LOD：远档 dream car 的三角形数少很多，外形（包围盒）差不多；近档和 T016 一样") {
    const gfx::DreamCarModel nearM = gfx::buildDreamCar(8, 0.75f);
    const gfx::DreamCarModel farM = gfx::buildDreamCar(4, 0.75f, true);
    CHECK(nearM.triangles == 5916);  // T016 记录的每辆 5916 个三角形：近档没变
    CHECK(farM.triangles * 3 < nearM.triangles);
    MESSAGE("每辆车三角形：近档 ", nearM.triangles, "  远档 ", farM.triangles);
    for (int k = 0; k < 3; ++k) {
        CHECK(std::abs(farM.boundsMin[k] - nearM.boundsMin[k]) < 0.05f);
        CHECK(std::abs(farM.boundsMax[k] - nearM.boundsMax[k]) < 0.05f);
    }
    // 尾灯位置、尺寸不分档
    CHECK(glm::length(farM.lampCenter[0] - nearM.lampCenter[0]) < 1e-6f);
    CHECK(glm::length(farM.lampSize - nearM.lampSize) < 1e-6f);
}
