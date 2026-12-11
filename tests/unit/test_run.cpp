#include <doctest/doctest.h>

#include "game/run.h"

using namespace game;

TEST_CASE("一局（T026）：每单送哪几样，箱子越送越空（D096）") {
    CHECK(orderItems(1) == (kFoodFries | kFoodCola));
    CHECK(orderItems(2) == (kFoodSoup | kFoodDumpling));
    CHECK(orderItems(3) == kFoodTub);
    // 三单正好分完满箱，没有重复
    CHECK((orderItems(1) | orderItems(2) | orderItems(3)) == kFoodAll);
    CHECK((orderItems(1) & orderItems(2)) == 0);
    CHECK((orderItems(2) & orderItems(3)) == 0);
    CHECK(itemsLeftAt(1) == kFoodAll);
    CHECK(itemsLeftAt(2) == (kFoodSoup | kFoodDumpling | kFoodTub));
    CHECK(itemsLeftAt(3) == kFoodTub);
}

TEST_CASE("一局（T026）：完好度只算这一单送的东西，两样取平均（D095）") {
    FoodFractions f;
    f.fries = 0.6;
    f.cola = 1.0;
    f.soup = 0.3;
    f.dumpling = 0.5;
    f.tub = 0.95;
    CHECK(orderIntegrity(orderItems(1), f) == doctest::Approx(0.8));
    CHECK(orderIntegrity(orderItems(2), f) == doctest::Approx(0.4));
    CHECK(orderIntegrity(orderItems(3), f) == doctest::Approx(0.95));
    CHECK(orderIntegrity(kFoodLegacy, f) == doctest::Approx(0.45));  // T013：汤和薯条的平均
    CHECK(orderIntegrity(0, f) == doctest::Approx(1.0));
}

TEST_CASE("一局（T026）：3 单走完进入一局结束，Enter 不再前进；新一局回到第 1 单") {
    Run r;
    r.start();
    CHECK(r.order() == 1);
    CHECK_FALSE(r.advance());  // 没结算不能前进
    for (int k = 1; k <= 3; ++k) {
        CHECK(r.order() == k);
        OrderRecord rec;
        rec.fines = k;
        r.record(rec);
        CHECK(r.recordOf(k).done);
        if (k < 3) {
            CHECK_FALSE(r.finished());
            CHECK(r.advance());
        }
    }
    CHECK(r.finished());
    CHECK_FALSE(r.advance());
    CHECK(r.recordOf(2).fines == 2);
    r.start();
    CHECK(r.order() == 1);
    CHECK_FALSE(r.finished());
    CHECK_FALSE(r.recordOf(1).done);
    CHECK(r.runs() == 2);
}

TEST_CASE("一局（T026）：R 只清当前这一单，前面几单的成绩不变") {
    Run r;
    r.start();
    OrderRecord a;
    a.result.integrity = 0.7;
    r.record(a);
    REQUIRE(r.advance());
    OrderRecord b;
    b.fines = 3;
    r.record(b);
    r.restartOrder();
    CHECK(r.order() == 2);
    CHECK_FALSE(r.recordOf(2).done);
    CHECK(r.recordOf(2).fines == 0);
    CHECK(r.recordOf(1).done);
    CHECK(r.recordOf(1).result.integrity == doctest::Approx(0.7));
    // 第 3 单结算后按 R：回到第 3 单进行中
    REQUIRE(r.advance() == false);  // 第 2 单清掉了，不能前进
    r.record(b);
    REQUIRE(r.advance());
    r.record(b);
    CHECK(r.finished());
    r.restartOrder();
    CHECK_FALSE(r.finished());
    CHECK(r.order() == 3);
}
