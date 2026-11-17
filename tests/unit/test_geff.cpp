#include <doctest/doctest.h>

#include <cmath>

#include <glm/gtc/quaternion.hpp>

#include "box/box_scene.h"
#include "game/scenes/box_test.h"
#include "ride/vehicle.h"

using core::InputState;
using core::Key;
using core::keyBit;

namespace {
constexpr double kDt = 1.0 / 120.0;

void runVehicle(ride::Vehicle& v, const ride::VehicleControls& c, const ride::VehicleParams& p, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) v.step(c, p, kDt);
}
glm::vec3 driveBoxTest(core::KeyBits keys, double seconds) {
    game::BoxTestDriver d;
    d.reset();
    const game::BoxTestParams p;
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) d.step(InputState{keys, 0}, p, kDt);
    return d.output().effectiveGravity();
}
}  // namespace

// A3：g_eff 的方向。坐标系 x 右、y 上、z 后。
TEST_CASE("g_eff 方向：box_test 键盘直驱（A1/A3）") {
    const game::BoxTestParams p;
    const glm::vec3 still = driveBoxTest(0, 1.0);
    CHECK(still.x == doctest::Approx(0.0));
    CHECK(still.y == doctest::Approx(-9.81));
    CHECK(still.z == doctest::Approx(0.0));

    const glm::vec3 accel = driveBoxTest(keyBit(Key::Throttle), 1.0);
    CHECK(accel.z == doctest::Approx(p.forward).epsilon(0.01));  // 加速：向后偏
    const glm::vec3 brake = driveBoxTest(keyBit(Key::Brake), 1.0);
    CHECK(brake.z == doctest::Approx(-p.forward).epsilon(0.01));  // 刹车：向前偏
    const glm::vec3 left = driveBoxTest(keyBit(Key::Left), 1.0);
    CHECK(left.x == doctest::Approx(p.lateral).epsilon(0.01));  // 左转：向右偏
    const glm::vec3 right = driveBoxTest(keyBit(Key::Right), 1.0);
    CHECK(right.x == doctest::Approx(-p.lateral).epsilon(0.01));
    // 空格：颠簸一次（T006 修订），竖直加速度走一个正弦周期：先被往上顶（东西更「重」），再下落（变「轻」）
    const glm::vec3 bumpUp = driveBoxTest(keyBit(Key::HardBrake), 0.25 * p.bumpTime);
    CHECK(bumpUp.y == doctest::Approx(-9.81 - p.vertical).epsilon(0.02));
    const glm::vec3 bumpDown = driveBoxTest(keyBit(Key::HardBrake), 0.75 * p.bumpTime);
    CHECK(bumpDown.y + 9.81 == doctest::Approx(p.vertical).epsilon(0.02));  // 比的是箱子的加速度，不是接近 0 的 g_eff
    CHECK(bumpDown.x == doctest::Approx(0.0));  // 颠簸只有竖直分量

    // 低通：按下 1 个时间常数后约到 63%
    const glm::vec3 early = driveBoxTest(keyBit(Key::Throttle), p.tau);
    CHECK(early.z == doctest::Approx(p.forward * (1.0 - std::exp(-1.0))).epsilon(0.02));
}

TEST_CASE("g_eff 方向：骑车时加速向后、刹车向前（A3）") {
    ride::VehicleParams p;
    ride::Vehicle v;
    v.reset();
    ride::VehicleControls c;
    c.throttle = true;
    runVehicle(v, c, p, 1.0);
    CHECK(v.boxInput().effectiveGravity().z > 2.0f);  // 加速：向后偏

    runVehicle(v, c, p, 4.0);  // 先到高速
    ride::VehicleControls b;
    b.brake = true;
    runVehicle(v, b, p, 0.5);
    CHECK(v.boxInput().effectiveGravity().z < -2.0f);  // 刹车：向前偏
}

TEST_CASE("g_eff 方向：骑车左转（A3，与倾角有关）") {
    // 先加速到高速，再左转 2 秒进入稳态
    auto turnLeft = [](double leanRatio) {
        ride::VehicleParams p;
        p.leanModel = 0.0;  // lean_ratio 只对旧的倾角跟随模型有效（T003b 之后默认是倾角动力学，D029）
        p.leanRatio = leanRatio;
        ride::Vehicle v;
        v.reset();
        ride::VehicleControls c;
        c.throttle = true;
        runVehicle(v, c, p, 5.0);
        c.left = true;
        runVehicle(v, c, p, 2.0);
        return v.boxInput();
    };
    // 车身不倒（lean_ratio = 0）：箱子坐标系里 g_eff 向右偏，就是「被甩向弯外」
    const auto upright = turnLeft(0.0);
    CHECK(upright.effectiveGravity().x > 3.0f);

    // 真实倾角（lean_ratio = 1）：车身倒向弯内，箱子坐标系里 g_eff 几乎垂直于箱底（T003 的协调转弯结论）；
    // 但在「水平坐标系」（去掉倾斜）里看，合力仍然向右偏
    const auto leaned = turnLeft(1.0);
    const glm::vec3 gBox = leaned.effectiveGravity();
    CHECK(std::abs(gBox.x) < 0.2f);
    const glm::vec3 gLevel = leaned.tilt * gBox;  // 箱子坐标 → 水平坐标（只去掉倾斜）
    MESSAGE("左转稳态：箱子坐标 g_eff.x = " << gBox.x << "，水平坐标 g_eff.x = " << gLevel.x);
    CHECK(gLevel.x > 3.0f);
}

TEST_CASE("碗的网格：法线单位长度、内壁朝上、尺寸与参数一致") {
    box::BoxGeometry g;
    std::vector<gfx::Vertex> v;
    std::vector<uint32_t> idx;
    box::bowlMeshData(g, 16, 6, v, idx);
    REQUIRE_FALSE(v.empty());
    CHECK(idx.size() % 3 == 0);
    float minY = 1e9f, maxY = -1e9f, maxR = 0;
    for (const auto& p : v) {
        CHECK(glm::length(p.normal) == doctest::Approx(1.0f).epsilon(1e-4));
        minY = std::min(minY, p.pos.y);
        maxY = std::max(maxY, p.pos.y);
        maxR = std::max(maxR, std::hypot(p.pos.x, p.pos.z));
    }
    CHECK(minY == doctest::Approx(g.floorY()));                      // 外壁底部坐在箱底上
    CHECK(maxY == doctest::Approx(g.bowlBottomY() + g.bowlDepth));  // 碗沿高度
    CHECK(maxR == doctest::Approx(g.bowlRadius + g.bowlThickness));
    for (uint32_t i : idx) CHECK(i < v.size());
    // 第一个顶点是内壁的最低点：法线竖直朝上
    CHECK(v[0].normal.y == doctest::Approx(1.0f));
}
