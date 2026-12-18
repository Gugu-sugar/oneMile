#include <doctest/doctest.h>
#include "game/scenes/street_materials.h"
#include <cmath>

TEST_CASE("T029c aggregate normals, repeatability and periodic borders") {
    constexpr int n=game::street::kAggregateSize;
    const auto a=game::street::aggregate(5);
    REQUIRE(a.valid());
    REQUIRE(a.channels==4);
    CHECK(a.data==game::street::aggregate(5).data);
    CHECK(a.data!=game::street::aggregate(6).data);
    CHECK_FALSE(game::street::aggregate(5,0).valid());
    bool valid=true;
    double edgeX=0,edgeY=0,inside=0;
    auto value=[&](int x,int y) {return int(a.data[(y*n+x)*4+2]);};
    for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
        int i=(y*n+x)*4;
        float nx=a.data[i]/127.5f-1,nz=a.data[i+1]/127.5f-1;
        if(nx*nx+nz*nz>=1 || a.data[i+3]<140 || a.data[i+3]>250) valid=false;
        double dx=std::abs(value(x,y)-value((x+1)%n,y));
        double dy=std::abs(value(x,y)-value(x,(y+1)%n));
        if(x==n-1) edgeX+=dx; else inside+=dx;
        if(y==n-1) edgeY+=dy; else inside+=dy;
    }
    CHECK(valid);
    // 两侧是相邻纹素而非同一点。跨缝亮度跳变应与同方向的内部格界相当。
    double ordinary=inside/(2*n*(n-1));
    CHECK(ordinary>5);
    CHECK(edgeX/n<ordinary*1.4);
    CHECK(edgeY/n<ordinary*1.4);
}
