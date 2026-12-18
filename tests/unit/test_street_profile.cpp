#include <doctest/doctest.h>
#include "game/scenes/street_profile.h"

namespace {
using namespace game::street;
TEST_CASE("街段计时按提交步号归属，含两端") {
    for(int n:{2589,2791,3509,4101}) CHECK(window(n)==-1);
    for(int n:{2590,2690,2790}) CHECK(window(n)==0);
    for(int n:{3510,3840,4100}) CHECK(window(n)==1);
}
TEST_CASE("先逐帧加总，再统计分位数，排除外层与重复合计") {
    Row a{},b{};
    a[Trees]={1,10,2,12,4};
    b[ShadowBegin+Trees]=a[Trees];
    for(auto* r:{&a,&b}) {
        (*r)[Ground].gpu=2;
        (*r)[BoxGround].gpu=3;
        (*r)[Scene].gpu=60;
        totals(*r);
        totals(*r);
        CHECK((*r)[PartsTotal].draws==2);
        CHECK((*r)[PartsTotal].tris==12);
        CHECK((*r)[PartsTotal].leaves==4);
    }
    CHECK(a[MainTotal].gpu==12);
    CHECK(b[ShadowTotal].gpu==10);
    CHECK(percentile({a[PartsTotal].gpu,b[PartsTotal].gpu},.95)==15);
    CHECK(percentile({10,0},.95)==doctest::Approx(9.5));
    CHECK(percentile({8,4,3,1},.5)==3.5);
    CHECK(percentile({},.5)==0);
}
TEST_CASE("查询漏配、空帧和重复区段均不混入有效对数") {
    Coverage c;
    CHECK_FALSE(c.accept(2,1,false));
    CHECK_FALSE(c.accept(0,0,false));
    CHECK_FALSE(c.accept(2,2,true));
    CHECK(c.accept(15,15,false));
    CHECK(c.pairs==15);
    CHECK(c.invalid==3);
}
}
