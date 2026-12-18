#include <doctest/doctest.h>
#include "game/scenes/street.h"
#include "game/scenes/street_shop.h"

TEST_CASE("T031 skyline stays outside gameplay and repeats by seed") {
    for(double block:{48.,62.,80.}) {
        ride::CityParams p;
        p.blockM=block;
        const auto city=ride::generateCity(p,5);
        const auto before=city.hash();
        auto collect=[&](unsigned seed) {
            std::vector<glm::vec3> data;
            game::skyline(city,seed,[&](glm::vec3 c,glm::vec3 s,glm::vec3 color){
                CHECK(glm::all(glm::greaterThan(s,glm::vec3(0))));
                const bool outside=c.x+s.x*.5<city.mapMin.x || c.x-s.x*.5>city.mapMax.x ||
                                   c.z+s.z*.5<city.mapMin.y || c.z-s.z*.5>city.mapMax.y;
                CHECK(outside);
                data.insert(data.end(),{c,s,color});
            });
            return data;
        };
        const auto first=collect(5);
        CHECK_FALSE(first.empty());
        CHECK(first==collect(5));
        CHECK(first!=collect(2));
        CHECK(city.hash()==before);
    }
}

TEST_CASE("T029a shop layout") {
    auto city=ride::generateCity(ride::CityParams{},5);
    auto a=game::selectShop(city,.33f,1.f,true);
    REQUIRE(a.index>=0);
    CHECK(a.index==game::selectShop(city,.33f,1.f).index);
    CHECK(a.width()>=13);
    CHECK(a.width()*.5f-a.shift()-a.halfShop()>=2.949f);
    CHECK(a.width()*.5f+a.shift()-a.halfShop()>=2.949f);
    CHECK(a.z-city.lineZ[2]-city.params.minorW*.5>=2.1);
    auto one=city.volumes[size_t(a.index)];
    city.volumes.clear();
    CHECK_FALSE(bool(game::selectShop(city,.33f,1.f)));
    city.volumes.push_back(one);
    city.volumes[0].height=3;
    CHECK_FALSE(bool(game::selectShop(city,.33f,1.f)));
    city.volumes[0]=one;
    city.volumes[0].footprint=ride::rectPoly({a.left,a.z},{a.left+6,a.z+4});
    CHECK_FALSE(bool(game::selectShop(city,.33f,1.f)));
}

TEST_CASE("T029 street follows generated kerbs and selects both frontages") {
    ride::CityParams p;
    for (double width : {8.0, 5.0}) {
        p.minorW = width;
        auto city = ride::generateCity(p, 5);
        game::StreetSample s(city);
        CHECK(s.end - s.start == doctest::Approx(p.blockM));
        CHECK(s.halfWidth * 2 == width);
        CHECK(s.axis == doctest::Approx(city.lineZ[2]));
        CHECK_FALSE(s.frontage({{s.start, s.axis-1}, {s.end, s.axis+1}}));
        bool north = false, south = false;
        for (const auto& v : city.volumes) {
            const auto r = ride::boundsOf(v.footprint);
            if (!s.frontage(r)) continue;
            if (r.center().y < s.axis) north = true;
            else south = true;
        }
        CHECK(north);
        CHECK(south);
    }
}
