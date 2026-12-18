#pragma once

#include "ride/city_gen.h"

namespace game {
// T029：第一列街区、横线 2。用布局求路缘，调街宽之后仍与真实路面重合。
struct StreetSample {
    float start, end, axis, halfWidth, walk;

    explicit StreetSample(const ride::CityLayout& city)
        : start(float(city.lineX[0] + city.params.majorW * 0.5)),
          end(float(city.lineX[1] - city.params.minorW * 0.5)),
          axis(float(city.lineZ[2])), halfWidth(float(city.params.minorW * 0.5)),
          walk(float(city.params.sidewalkM)) {}

    // 按最近一面到路中心的距离挑临街建筑，避免给后排也加雨棚。
    bool frontage(const ride::Rect2& r) const {
        const double nearEdge = r.center().y < axis ? axis - r.max.y : r.min.y - axis;
        return r.min.x >= start && r.max.x <= end &&
               nearEdge >= halfWidth && nearEdge <= halfWidth + walk + 8.0;
    }
};
// T031：两圈远楼只提供渲染实例。沿边按等距格子排布，独立整数散列不推进城市随机流。
template<class Add>
void skyline(const ride::CityLayout& city, std::uint64_t seed, Add add) {
    const glm::vec2 lo(city.mapMin), hi(city.mapMax);
    const glm::vec2 center=(lo+hi)*.5f;
    const float half=(hi.x-lo.x)*.5f;
    for(int side=0;side<4;++side) {
        const glm::vec2 out=side==0 ? glm::vec2(1,0) : side==1 ? glm::vec2(-1,0) :
                            side==2 ? glm::vec2(0,1) : glm::vec2(0,-1);
        const glm::vec2 along(-out.y,out.x);
        for(int row=0;row<2;++row) {
            const float radius=half+(row ? 54.f : 21.f);
            const int count=int((radius-8.f)/9.f);
            const float pitch=2.f*(radius-8.f)/float(count);
            for(int i=0;i<count;++i) {
                unsigned key=unsigned(seed)^unsigned(seed>>32)^unsigned((side*2+row)*1024+i);
                key=(key^(key>>16))*0x7feb352du;
                key=(key^(key>>15))*0x846ca68bu;
                key^=key>>16;
                const float h=(row ? 23.f : 7.f)+float(key%15u)*(row ? 1.6f : .8f);
                const auto p=center+out*radius+along*((float(i)+.5f-.5f*float(count))*pitch);
                const auto size=glm::abs(out)*15.f+glm::abs(along)*(pitch-1.f-float((key>>8)%5u));
                add(glm::vec3(p.x,h*.5f-.1f,p.y),glm::vec3(size.x,h,size.y),
                    glm::mix(glm::vec3(.49f,.56f,.61f),glm::vec3(.74f,.70f,.61f),float(key%97u)/96.f));
            }
        }
    }
}
}  // namespace game
