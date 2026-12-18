#pragma once
#include "game/scenes/street.h"
#include "gfx/texture.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace game {
// 只存绘制布局。x 向东，z 越小越靠街道，南侧楼的正面朝 -Z。
struct ShopLayout {
    int index = -1;
    float left{}, right{}, z{}, height{}, depth{};
    float width() const { return right-left; }
    float halfShop() const { return std::min(4.3f,width()*.27f); }
    // 靠东布置，让来车先看到侧招。给单元门和门牌留出净宽。
    float shift() const { return std::max(0.f,width()*.5f-halfShop()-2.95f); }
    explicit operator bool() const { return index >= 0; }
};

inline ShopLayout selectShop(const ride::CityLayout& city, float anchor, float depth, bool log=false) {
    StreetSample s(city);
    const float target = s.start + anchor*(s.end-s.start);
    ShopLayout result;
    float best = s.end-s.start+1;
    for (size_t i=0; i<city.volumes.size(); ++i) {
        const auto& v = city.volumes[i];
        const auto r = ride::boundsOf(v.footprint);
        if (!s.frontage(r) || r.center().y < s.axis) continue;
        if (log) std::fprintf(stderr,"[INFO] T029a #%zu x %.2f..%.2f z %.2f h %.2f\n",i,r.min.x,r.max.x,r.min.y,v.height);
        if (r.size().x < 13 || r.size().y < depth+.3 || v.height < 7.1 ||
            r.min.y-s.axis-s.halfWidth < 2.1) continue;
        const float lo=float(r.min.x), hi=float(r.max.x);
        const float dist=std::abs(target-std::clamp(target,lo,hi));
        if(dist>=best) continue;
        best=dist;
        result={int(i),lo,hi,float(r.min.y),float(v.height),depth};
    }
    return result;
}

gfx::Image shopLetters();
} // namespace game
