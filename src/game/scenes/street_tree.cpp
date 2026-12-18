#include "game/scenes/street_tree.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <glm/gtc/matrix_transform.hpp>
#include "core/rng.h"
#include "core/tuning.h"
#include "gfx/bspline.h"
#include "gfx/frustum.h"
#include "gfx/lod.h"

namespace game::trees {
namespace {
using glm::vec3;
constexpr vec3 kUp(0,1,0);
constexpr float kTurn = 6.2831853f;
struct Bud {
    int parent;
    unsigned path;
    float azimuth, elevation, length, radius;
};
vec3 radial(float a) { return {std::cos(a),0,std::sin(a)}; }
float sample(core::Pcg32& rng, float a,float b) { return float(rng.range(a,b)); }
}

Shape grow(uint64_t seed, unsigned slot) {
    Shape shape;
    auto& wood = shape.wood;
    core::Pcg32 rng(seed, 800 + slot);
    const float phase = sample(rng,0,kTurn);
    vec3 fork = radial(phase)*.13f + kUp*sample(rng,2.68f,2.94f);
    wood.push_back({{},fork,radial(phase+2.f)*.095f,.18f,.113f,-1,0,1});
    std::vector<Bud> buds;
    for(int j=0;j<3;++j) {
        if(j) {
            const vec3 next = fork + kUp*.23f - radial(phase)*.06f;
            wood.push_back({fork,next,{},wood.back().tip,wood.back().tip*.84f,j-1,0,1});
            fork = next;
        }
        buds.push_back({j,unsigned(4+j),phase+float(j)*2.35f+sample(rng,-.22f,.22f),
                        .73f+float(j)*.24f,sample(rng,1.26f,1.58f),wood.back().tip*(j==2?.94f:.65f)});
    }
    // A → F [侧芽] [可选侧芽] 延续芽。每轮只读本代，路径用四进制追加子序号。
    // 这样一根枝条的随机选择不依赖其它枝条的展开顺序，也不消耗城市生成器。
    for(int level=1;level<=3;++level) {
        std::vector<Bud> next;
        for(const Bud& b:buds) {
            core::Pcg32 branch(seed+slot,b.path);
            const vec3 dir = radial(b.azimuth)*std::cos(b.elevation)+kUp*std::sin(b.elevation);
            const vec3 root = wood[b.parent].end;
            const vec3 end = root + dir*b.length;
            const int index = int(wood.size());
            const float tip = b.radius*(level==3?.38f:.79f);
            wood.push_back({root,end,(radial(b.azimuth+1.6f)*sample(branch,-.14f,.14f)-kUp*.115f)*b.length,
                            b.radius,tip,b.parent,level,b.path});
            if(level<3) {
                const int count = branch.chance(.83)?3:2;
                const float sign = branch.chance(.5)?1.f:-1.f;
                for(int j=0;j<count;++j) {
                    const float turn = j==0?sample(branch,-.37f,.37f):sign*(j==1?1.f:-1.f)*sample(branch,.83f,1.48f);
                    // 给延续芽多留一些截面积。子截面之和不超过父段末端。
                    const float share = j==0?.46f:.54f/float(count-1);
                    float el = b.elevation+sample(branch,-.34f,.48f)-(j?.30f:0.f);
                    if(root.y<3.3f) el=std::max(el,.52f); // 修掉过低的横枝，给路面和店招留空
                    next.push_back({index,b.path*4+unsigned(j),b.azimuth+turn,std::clamp(el,.12f,1.49f),
                                    b.length*sample(branch,.69f,.87f),tip*std::sqrt(share)});
                }
            } else {
                // 终止芽长出放射状短梢，每片叶的叶柄都落在短梢上。
                for(unsigned j=0;j<12;++j) {
                    const float a = b.azimuth+float(j)*2.40f;
                    const float h = sample(branch,-.57f,1.f);
                    vec3 d = glm::normalize(radial(a)*std::sqrt(1-h*h)+kUp*h+dir*.28f);
                    if(end.y<4.6f) d.y=std::max(d.y,.04f);
                    shape.shoots.push_back({end,end+d*sample(branch,.44f,.84f),{},tip*.72f,.002f,
                                            index,4,b.path*16+j});
                }
            }
        }
        buds.swap(next);
    }
    return shape;
}

Geometry sweep(const Shape& shape, int lod) {
    Geometry g;
    const auto knots=gfx::KnotVector::clamped(4,3);
    auto tube=[&](const Branch& b) {
        const int sides = std::max(3,11-2*lod-2*b.level);
        const int steps = b.level>=3?1:std::max(1,7-2*lod-b.level);
        vec3 delta=b.end-b.start;
        const std::vector<glm::dvec3> control{b.start,b.start+delta*.3f+b.bend,
                                             b.start+delta*.67f+b.bend*.45f,b.end};
        vec3 axis=std::abs(glm::normalize(delta).x)>.9f?kUp:vec3(1,0,0);
        for(int i=0;i<=steps;++i) {
            const float t=float(i)/float(steps);
            vec3 p=glm::mix(b.start,b.end,t), tangent=glm::normalize(delta);
            if(steps>1) {
                const auto c=gfx::evalCurve(knots,control,t);
                p=vec3(c.p);
                tangent=glm::normalize(vec3(c.d1));
            }
            // 把上一环的横轴投到新切平面。首环埋入父枝，避免分叉处露出缝隙。
            axis=glm::normalize(axis-tangent*glm::dot(axis,tangent));
            const vec3 across=glm::cross(tangent,axis);
            const float r=glm::mix(b.radius,b.tip,t);
            if(!i && b.parent>=0) p-=tangent*(r*.55f);
            const unsigned base=unsigned(g.vertices.size());
            for(int j=0;j<sides;++j) {
                const float a=kTurn*float(j)/float(sides);
                const vec3 n=axis*std::cos(a)+across*std::sin(a);
                g.vertices.push_back({p+r*n,n});
                if(i) {
                    const unsigned l=base+j, h=base+(j+1)%sides;
                    g.indices.insert(g.indices.end(),{l-sides,h-sides,l,l,h-sides,h});
                }
            }
            if(i==steps) for(int j=2;j<sides;++j)
                g.indices.insert(g.indices.end(),{base,base+j-1,base+j});
        }
    };
    for(const auto& b:shape.wood) tube(b);
    for(size_t i=0;i<shape.shoots.size();i+=(size_t(1)<<lod)) tube(shape.shoots[i]);
    return g;
}

// 叶片局部 +Y 从叶柄到叶尖，+Z 为叶面。折起中脉，叶尖下垂。
// 外轮廓由三角形本身定义，太阳和骑行相机不需要额外的透明裁切。
Geometry blade(int lod) {
    Geometry g;
    auto point=[&](float x,float y,float z) {
        g.vertices.push_back({{x,y,z},glm::normalize(vec3(x*.52f,y*.54f-.14f,1))});
    };
    point(0,0,0);
    point(-.46f,.42f,0);
    point(0,1,-.11f);
    point(.46f,.42f,0);
    if(lod==2) g.indices={0,3,2,0,2,1};
    else {
        point(0,.42f,.085f);
        point(-.32f,.73f,-.034f);
        point(.32f,.73f,-.034f);
        g.indices={0,4,1,0,3,4,1,4,5,4,2,5,4,6,2,4,3,6};
    }
    return g;
}

std::vector<gfx::InstanceData> foliage(const Shape& shape,int lod) {
    std::vector<gfx::InstanceData> out;
    for(size_t i=0;i<shape.shoots.size();i+=(size_t(1)<<lod)) {
        const auto& s=shape.shoots[i];
        core::Pcg32 rng(s.path,71);
        const vec3 d=glm::normalize(s.end-s.start);
        const vec3 a=glm::normalize(glm::cross(d,std::abs(d.y)<.95f?kUp:vec3(1,0,0)));
        const vec3 b=glm::cross(d,a);
        const float phase=sample(rng,0,kTurn);
        const float tone=sample(rng,-.14f,.14f);
        for(int j=0;j<12;++j) {
            const float angle=phase+2.4f*float(j);
            const float t=.13f+.87f*float(j)/11;
            const vec3 p=glm::mix(s.start,s.end,t);
            const vec3 y=glm::normalize((a*std::cos(angle)+b*std::sin(angle))*.81f+d*.66f-kUp*.22f);
            const vec3 x=glm::normalize(glm::cross(y,std::abs(y.y)<.94f?kUp:vec3(1,0,0)));
            const vec3 z=glm::cross(x,y);
            // 每降一档保留一半短梢，扩大代表叶片，尽量保持冠层投影面积。
            const float len=sample(rng,.208f,.344f)*(lod==0?1.f:lod==1?1.39f:1.93f);
            const float light=std::clamp(.28f*t+.19f*(p.y-3.8f)+tone+sample(rng,-.14f,.14f),0.f,1.f);
            gfx::InstanceData leaf;
            leaf.model=glm::mat4(glm::vec4(x*len*.59f,0),glm::vec4(y*len,0),
                                 glm::vec4(z*len,0),glm::vec4(p,1));
            leaf.color=glm::mix(vec3(.226f,.415f,.158f),vec3(.658f,.797f,.269f),light);
            out.push_back(leaf);
        }
    }
    return out;
}

void Grove::clear() { m_sites.clear(); }

void Grove::plant(uint64_t seed,int side,int slot,vec3 root) {
    const int id=(slot+(side<0?2:0))%kShapes;
    Model& model=m_models[id];
    if(!model.wood[0].valid()) {
        const Shape shape=grow(seed,id);
        for(int l=0;l<3;++l) {
            const auto mesh=sweep(shape,l);
            model.wood[l].create(mesh.vertices,mesh.indices);
            model.leaves[l]=foliage(shape,l);
            if(!m_leaf[l].valid()) {
                const auto leaf=blade(l);
                m_leaf[l].create(leaf.vertices,leaf.indices);
            }
            // 包围球以离地 3 m 为中心，叶片从叶柄向外最远不到 0.8 m。
            for(auto& v:mesh.vertices) model.radius=std::max(model.radius,glm::length(v.pos-kUp*3.f));
            for(auto& v:model.leaves[l])
                model.radius=std::max(model.radius,glm::length(vec3(v.model[3])-kUp*3.f)+.8f);
        }
    }
    core::Pcg32 rng(seed,1000+slot*2+(side>0));
    float scale=sample(rng,.97f,1.09f);
    auto& site=m_sites.emplace_back();
    site.shape=id;
    site.trunk.model=glm::scale(glm::rotate(glm::translate(glm::mat4(1),root),sample(rng,0,kTurn),kUp),vec3(scale));
    site.trunk.color=vec3(.46f,.377f,.29f);
    site.center=root+kUp*(3.f*scale);
    site.radius=model.radius*scale;
    const vec3 tint(sample(rng,.84f,1.09f),sample(rng,.92f,1.04f),sample(rng,.86f,1.1f));
    for(int l=0;l<3;++l) {
        site.leaves[l]=model.leaves[l];
        for(auto& v:site.leaves[l]) {
            v.model=site.trunk.model*v.model;
            v.color*=tint;
        }
    }
}

void Grove::select(vec3 eye) {
    const auto& t=core::Tuning::instance();
    const float nearM=float(t.f("swarm.lod_near_m"));
    const float edges[]={nearM,std::max(nearM,float(t.f("swarm.lod_mid_m")))};
    const float hyst=float(t.f("swarm.lod_hyst"));
    for(auto& s:m_sites) {
        const float dist=glm::length(eye-s.center);
        const int lod=gfx::pickLod(s.lod,dist,edges,2,hyst);
        if(lod!=s.lod) {
            const auto tris=(m_models[s.shape].wood[lod].indexCount()+m_leaf[lod].indexCount()*s.leaves[lod].size())/3;
            std::fprintf(stderr,"[INFO] T029b x=%.1f z=%.1f d=%.2f LOD %d -> %d tris=%zu\n",
                         s.center.x,s.center.z,dist,s.lod,lod,tris);
        }
        s.lod=lod;
    }
}

Work Grove::draw(gfx::Shader& shader,const glm::mat4& clip,bool shadow) {
    Work work;
    const gfx::Frustum fr(clip);
    for(int l=0;l<3;++l) {
        int draws=0,count=0,tris=0;
        shader.set("uKind",14.f);
        for(int id=0;id<kShapes;++id) {
            m_visible.clear();
            for(auto& s:m_sites)
                if(s.shape==id && s.lod==l && fr.sphereVisible(s.center,s.radius)) m_visible.push_back(s.trunk);
            if(m_visible.empty()) continue;
            auto& wood=m_models[id].wood[l];
            wood.setInstances(m_visible);
            wood.draw();
            ++draws;
            count+=wood.instanceCount();
            tris+=wood.indexCount()/3*wood.instanceCount();
        }
        if(count) {
            m_visible.clear();
            for(auto& s:m_sites) if(s.lod==l && fr.sphereVisible(s.center,s.radius))
                m_visible.insert(m_visible.end(),s.leaves[l].begin(),s.leaves[l].end());
            shader.set("uKind",3.f);
            m_leaf[l].setInstances(m_visible);
            m_leaf[l].draw();
            ++draws;
            tris+=m_leaf[l].indexCount()/3*m_leaf[l].instanceCount();
        }
        work.draws+=draws;
        work.tris+=tris;
        if(count) work.leaves+=m_leaf[l].instanceCount();
        if(!shadow && count!=m_lastCount[l]) {
            std::fprintf(stderr,"[INFO] T029b L%d trees=%d leaves=%d tris=%d draws=%d\n",
                         l,count,count?m_leaf[l].instanceCount():0,tris,draws);
            m_lastCount[l]=count;
        }
    }
    return work;
}
} // namespace game::trees
