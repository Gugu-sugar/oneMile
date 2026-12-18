// T026：交警路口（挑路口、站位、沿路线还有多远、是不是交警路口）
#include <doctest/doctest.h>

#include <algorithm>
#include <set>

#include "game/police_fx.h"
#include "ride/city_gen.h"
#include "ride/traffic.h"

using namespace game;

namespace {
ride::TrafficLights cityLights(std::uint64_t seed) {
    const ride::CityParams cp;
    const ride::CityLayout city = ride::generateCity(cp, seed);
    return ride::TrafficLights::build(city, ride::TrafficParams{}, seed);
}
}  // namespace

TEST_CASE("T026 交警：同一种子挑出同样的路口；数量对、不重复；至少一个在路线上") {
    const ride::TrafficLights L = cityLights(1);
    REQUIRE(L.lights().size() >= 3);
    // 一条路线：车 → 第 3、第 5 盏灯所在的路口 → 目的地
    const glm::dvec2 a = L.lights()[3].center, b = L.lights()[5].center;
    const std::vector<glm::dvec2> route = {a + glm::dvec2(-50, 0), a, b, b + glm::dvec2(0, 40)};
    for (int trial = 0; trial < 20; ++trial) {
        core::Pcg32 r1(7 + trial, 0x7026), r2(7 + trial, 0x7026);
        const std::vector<int> p1 = pickPoliceLights(L, route, 2, r1), p2 = pickPoliceLights(L, route, 2, r2);
        CHECK(p1 == p2);
        REQUIRE(p1.size() == 2);
        CHECK(p1[0] != p1[1]);
        CHECK((p1[0] == 3 || p1[0] == 5));  // 第一个从路线上挑
    }
    core::Pcg32 r(1, 0x7026);
    CHECK(pickPoliceLights(L, route, 0, r).empty());
    const std::vector<int> many = pickPoliceLights(L, route, 1000, r);
    CHECK(many.size() == L.lights().size());  // 路口不够时全给
    CHECK(std::set<int>(many.begin(), many.end()).size() == many.size());
}

TEST_CASE("T026 交警：站在灯杆外侧的人行道上、面朝路口中心") {
    const ride::TrafficLights L = cityLights(1);
    for (int i = 0; i < static_cast<int>(L.lights().size()); ++i) {
        const PolicePost p = placePolice(L, i, 1.2);
        const glm::dvec2 c = L.lights()[static_cast<size_t>(i)].center;
        const glm::dvec2 pole = L.approaches()[static_cast<size_t>(L.lights()[static_cast<size_t>(i)].approaches.front())].pole;
        CHECK(glm::length(p.pos - pole) == doctest::Approx(1.2));
        CHECK(glm::length(p.pos - c) > glm::length(pole - c));  // 比灯杆离路口更远（不进车行道）
        const glm::dvec2 front(-std::sin(p.yaw), -std::cos(p.yaw));
        CHECK(glm::dot(front, glm::normalize(c - p.pos)) == doctest::Approx(1.0));
    }
}

TEST_CASE("T026 交警：沿路线到交警路口的距离；闯的是不是交警路口") {
    const ride::TrafficLights L = cityLights(1);
    const glm::dvec2 a = L.lights()[3].center, b = L.lights()[5].center;
    const glm::dvec2 car = a + glm::dvec2(-50, 0);
    const std::vector<glm::dvec2> route = {car, a, b, b + glm::dvec2(0, 40)};
    const std::vector<PolicePost> posts = {placePolice(L, 5, 1.2)};
    CHECK(policeAheadM(route, L, posts) == doctest::Approx(50.0 + glm::length(b - a)));
    CHECK(policeAheadM(route, L, {}) == -1.0);
    CHECK(policeAheadM({car, b + glm::dvec2(0, 40)}, L, posts) == -1.0);  // 路线不经过
    const int approachOf5 = L.lights()[5].approaches.front(), approachOf3 = L.lights()[3].approaches.front();
    CHECK(isPoliceLight(L, approachOf5, posts));
    CHECK_FALSE(isPoliceLight(L, approachOf3, posts));
    CHECK_FALSE(isPoliceLight(L, -1, posts));
}

TEST_CASE("T026 交警模型：右臂按 4 s 一圈抬起、放下") {
    const PoliceModel m;
    std::vector<glm::vec3> e;
    m.pose(0.0f, e);
    CHECK(e[static_cast<size_t>(m.armR())].z == doctest::Approx(0.05f));
    m.pose(1.45f, e);
    CHECK(e[static_cast<size_t>(m.armR())].z == doctest::Approx(1.45f));  // 抬着
    float peak = 0.0f;
    for (int k = 0; k <= 400; ++k) {
        m.pose(0.01f * static_cast<float>(k), e);
        peak = std::max(peak, e[static_cast<size_t>(m.armR())].z);
    }
    CHECK(peak < 1.55f);  // 不冲过头（约 89° 以内）
    m.pose(4.0f, e);
    CHECK(e[static_cast<size_t>(m.armR())].z == doctest::Approx(0.05f));  // 一圈回到原处
}

TEST_CASE("T030 交警白手套从腰侧抬起，帽和躯干保持高度") {
    PoliceModel model;
    std::vector<glm::vec3> pose;
    for (float t : {0.f,1.45f,4.f}) {
        model.pose(t,pose);
        glm::vec3 hand(0);
        float crown = 0.f;
        int parts = 0;
        model.emit(glm::mat4(1),pose,[&](const glm::mat4& m,int color) {
            ++parts;
            if (color != PoliceModel::kWhite) return;
            if (m[3].x > hand.x) hand = glm::vec3(m[3]);
            crown = std::max(crown,m[3].y);
        });
        CHECK(parts == 28);
        CHECK(crown == doctest::Approx(1.77f));
        if (t == 1.45f) {
            CHECK(hand.x > .8f);
            CHECK(hand.y > 1.3f);
        } else {
            CHECK(hand.x < .3f);
            CHECK(hand.y < .9f);
        }
    }
}
