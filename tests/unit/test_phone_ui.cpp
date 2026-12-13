#include <doctest/doctest.h>
#include <cmath>

#include "ui/phone_ui.h"
#include "ui/layout.h"

using namespace ui;

TEST_CASE("T028 OneMile 整个开箱过程不拉伸机身") {
    for(int i=0;i<=100;++i){
        const auto r=computeSettleLayout(i*.01f,1600,900,{.3815,.382,4}).phone;
        const auto l=phoneLayout(0,0,float(r.w),float(r.h));
        CHECK(l.device.w/l.device.h==doctest::Approx(598./332));
        CHECK(l.map.w==doctest::Approx(l.screen.h));
        CHECK(l.device.x>=0);
        CHECK(l.device.y>=0);
        if(i==100){CHECK(r.w==736);CHECK(r.h==414);}
    }
}

TEST_CASE("T028 地图在停车时保留 到开盖才让位给餐品 计分跟随动画") {
    PhoneData d;
    d.cardDuration=3;d.cardS=3;
    CHECK(phoneMotion(d).reveal==1);
    d.cardS=.25;
    CHECK(phoneMotion(d).reveal<1);
    CHECK(phoneMotion(d).reveal>0);
    d.phase=1;
    CHECK(phoneMotion(d).lift==0);
    d.phase=2;d.settlePhase=1;d.opening=.45f;
    CHECK(phoneMotion(d).lift==1);
    CHECK(phoneMotion(d).reveal==0);
    d.opening=.8f;
    CHECK(phoneMotion(d).reveal>0);
    CHECK(phoneMotion(d).reveal<1);
    d.settlePhase=2;d.lineDelay=.2;d.settleElapsed=.4;
    CHECK(phoneMotion(d).score==doctest::Approx(.5));
    d.lineDelay=0;
    CHECK(phoneMotion(d).score==1);
    d.settlePhase=3;d.lineDelay=.2;d.settleElapsed=0;
    CHECK(phoneMotion(d).score==1);
}

TEST_CASE("T028 点击只生成一个可录制的按键脉冲 重开清除明细") {
    PhoneState s;
    s.pending=core::keyBit(core::Key::NextOrder);
    CHECK(core::formatKeys(s.takeKeys())=="ENTER");
    CHECK(s.takeKeys()==0);
    s.pending=core::keyBit(core::Key::Restart);
    s.page=PhonePage::Detail;
    s.reset();
    CHECK(s.takeKeys()==0);
    CHECK(s.page==PhonePage::Navigation);
}

TEST_CASE("T028 手机在现有分栏下地图保持正方形且所有区域留在屏幕内") {
    for (int width : {1280,1600,1920}) {
        const float w=static_cast<float>(std::lround(width*.3815));
        const float h=static_cast<float>(std::lround(width*9.0/16*.382));
        const auto l=phoneLayout(31,57,w,h);
        CHECK_FALSE(l.compact);
        CHECK(l.map.w==doctest::Approx(l.map.h));
        CHECK(l.map.w>180);
        CHECK(l.info.x>=l.map.x+l.map.w);
        CHECK(l.info.x+l.info.w<=l.screen.x+l.screen.w);
        CHECK(l.info.y+l.info.h<l.tabs.y);
        CHECK(l.device.x>=31);
        CHECK(l.device.y+l.device.h<=57+h);
    }
    CHECK(phoneLayout(0,0,0,100).compact);
    CHECK(phoneLayout(0,0,200,90).compact);
}
TEST_CASE("T028 地图投影与航向遵守世界坐标约定") {
    const PhoneRect map{10,20,200,200};
    const glm::dvec2 world{31,-78};
    CHECK(glm::length(phoneMapPoint(world,world,100,map)-glm::dvec2(110,120))<1e-9);
    CHECK(phoneMapPoint(world+glm::dvec2(10,0),world,100,map).x==doctest::Approx(130));
    CHECK(phoneMapPoint(world+glm::dvec2(0,-10),world,100,map).y==doctest::Approx(100));
    CHECK(phoneHeading(0).y==doctest::Approx(-1));
    CHECK(phoneHeading(3.141592653589793/2).x==doctest::Approx(-1));
    CHECK(std::isfinite(phoneMapPoint(world,world,0,map).x));
}
TEST_CASE("T028 离屏目的地沿中心射线落在地图边缘并保留方向") {
    const PhoneRect map{0,0,200,200};
    CHECK(glm::length(phoneMapEdge({50,60},map,10)-glm::dvec2(50,60))<1e-9);
    CHECK(glm::length(phoneMapEdge({500,100},map,10)-glm::dvec2(190,100))<1e-9);
    CHECK(glm::length(phoneMapEdge({-300,-300},map,10)-glm::dvec2(10,10))<1e-9);
    const auto far=phoneMapEdge({500,300},map,10);
    CHECK(far.x==doctest::Approx(190));
    CHECK((far.y-100)/(far.x-100)==doctest::Approx(.5));
    CHECK(glm::length(phoneMapEdge({900,900},map,999)-glm::dvec2(100,100))<1e-9);
}
TEST_CASE("T028 道路标签与城市网格和目的地实际所在侧一致") {
    const auto city=ride::generateCity({},5);
    const double x=city.lineX[2],z=(city.lineZ[2]+city.lineZ[3])*.5;
    CHECK(phoneDestinationLabel(city,{x+3,z})=="三街 · 东侧送达点");
    CHECK(phoneDestinationLabel(city,{x-3,z})=="三街 · 西侧送达点");
    const double mid=(city.lineX[2]+city.lineX[3])*.5;
    CHECK(phoneDestinationLabel(city,{mid,city.lineZ[4]+2})=="五路 · 南侧送达点");
    CHECK(phoneDestinationLabel(city,{mid,city.lineZ[4]-2})=="五路 · 北侧送达点");
}
TEST_CASE("T028 通知最多两条 去重不延命 物理时刻准确过期 历史有界") {
    PhoneNotices q;
    q.push(PhoneEvent::Crash,"碰撞",1,4);
    q.push(PhoneEvent::Crash,"碰撞更新",2,4);
    REQUIRE(q.visible().size()==1);
    CHECK(q.visible().front().expires==5);
    CHECK(q.visible().front().text=="碰撞更新");
    q.push(PhoneEvent::Police,"交警",3,4);
    q.push(PhoneEvent::Fine,"罚款",4,4);
    REQUIRE(q.visible().size()==2);
    CHECK(q.visible().front().event==PhoneEvent::Police);
    q.expire(7);REQUIRE(q.visible().size()==1);
    CHECK(q.visible().front().event==PhoneEvent::Fine);
    q.expire(8);CHECK(q.visible().empty());
    for(int i=0;i<20;++i)q.push(PhoneEvent::Foot,"撑地",i*10.0,1);
    CHECK(q.history().size()==12);
    q.clear();CHECK(q.history().empty());CHECK(q.visible().empty());
}
TEST_CASE("T028 状态观察只在事件边沿通知 页面选择不影响模拟输入") {
    PhoneState state;PhoneObservation x;
    state.observe(x,0,4);CHECK(state.notices.history().empty());
    x.crash=true;state.observe(x,1,4);state.observe(x,2,4);
    REQUIRE(state.notices.history().size()==1);
    x.crash=false;x.walking=true;state.observe(x,3,4);
    x.walking=false;x.foot=true;state.observe(x,4,4);
    x.police=true;state.observe(x,5,4);
    x.fines=1;x.fineYuan=5;state.observe(x,6,4);
    CHECK(state.notices.history().back().event==PhoneEvent::Fine);
    CHECK(state.notices.history().back().text.find("5")!=std::string::npos);
    x.late=true;state.observe(x,7,4);
    x.phase=2;x.canceled=true;state.observe(x,8,4);
    CHECK(state.notices.history().back().event==PhoneEvent::Canceled);
    state.page=PhonePage::Income;state.observe(x,15,4);CHECK(state.notices.visible().empty());
    state.reset();CHECK(state.page==PhonePage::Navigation);CHECK(state.notices.history().empty());
    x={};x.phase=2;state.observe(x,16,4);
    CHECK(state.notices.history().back().event==PhoneEvent::Delivered);
}
