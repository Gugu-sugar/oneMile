#include "game/scenes/street_materials.h"
#include "core/rng.h"
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>

namespace game::street {
namespace {
struct Stone { float x, z, gray, rough; };
int wrap(int x,int n) { return (x%n+n)%n; }
uint8_t pack(float v) { return uint8_t(std::lround(std::clamp(v,0.f,1.f)*255)); }
}

gfx::Image aggregate(uint64_t seed,int size) {
    if(size<2 || size>4096) return {};
    // 每格放一个扰动中心。查表绕回，用未绕回的格坐标量距离，两边接缝共用同一粒石子。
    constexpr int cells=56;
    core::Pcg32 rng(seed,2903);
    std::vector<Stone> stones(cells*cells);
    for(auto& s:stones)
        s={float(rng.range(.12,.88)),float(rng.range(.12,.88)),float(rng.range(.18,.86)),float(rng.range(.62,.92))};
    gfx::Image img{size,size,4,{}};
    img.data.resize(size*size*4);
    std::vector<float> height(size*size);
    for(int z=0;z<size;++z) for(int x=0;x<size;++x) {
        float u=(x+.5f)*cells/size,v=(z+.5f)*cells/size;
        float first=100,second=100;
        Stone nearest{};
        for(int j=int(v)-2;j<=int(v)+2;++j) for(int i=int(u)-2;i<=int(u)+2;++i) {
            const auto& s=stones[wrap(j,cells)*cells+wrap(i,cells)];
            float dx=u-i-s.x,dz=v-j-s.z,d=dx*dx+dz*dz;
            if(d<first) {
                second=first;
                first=d;
                nearest=s;
            } else second=std::min(second,d);
        }
        // 两个距离相等的位置是骨料边缘。向内圆滑过渡，沥青结合料比石面暗且略低。
        float dist=std::sqrt(first);
        float mask=glm::smoothstep(.015f,.18f,std::sqrt(second)-dist)*(1-glm::smoothstep(.34f,.68f,dist));
        float grit=float(rng.range(-1,1));
        int k=z*size+x;
        height[k]=.0011f*mask*(1-.42f*dist)+.00021f*grit;
        img.data[k*4+2]=pack(glm::mix(.29f,nearest.gray,mask)+.13f*grit);
        img.data[k*4+3]=pack(glm::mix(.86f,nearest.rough,mask)+.04f*grit);
    }
    const float invStep=.5f*size/kAggregateMeters;
    auto h=[&](int x,int z){return height[wrap(z,size)*size+wrap(x,size)];};
    for(int z=0;z<size;++z) for(int x=0;x<size;++x) {
        // 世界坐标高度以米计。中心差分两侧相隔 2 个纹素，法线朝世界 +Y。
        glm::vec3 n=glm::normalize(glm::vec3((h(x-1,z)-h(x+1,z))*invStep,1,(h(x,z-1)-h(x,z+1))*invStep));
        int k=(z*size+x)*4;
        img.data[k]=pack(.5f+.5f*n.x);
        img.data[k+1]=pack(.5f+.5f*n.z);
    }
    return img;
}
} // namespace game::street
