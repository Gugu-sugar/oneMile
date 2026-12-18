#include <doctest/doctest.h>
#include "game/scenes/street_tree.h"
#include "gfx/lod.h"

namespace {
using namespace game::trees;
bool valid(const Geometry& mesh) {
    if(mesh.indices.empty() || mesh.indices.size()%3) return false;
    for(auto& v:mesh.vertices) {
        if(!std::isfinite(glm::length(v.pos)) || !(std::abs(glm::length(v.normal)-1.f)<.001f)) return false;
    }
    for(auto i:mesh.indices) if(i>=mesh.vertices.size()) return false;
    for(size_t i=0;i<mesh.indices.size();i+=3) {
        const auto& a=mesh.vertices[mesh.indices[i]].pos;
        const auto& b=mesh.vertices[mesh.indices[i+1]].pos;
        const auto& c=mesh.vertices[mesh.indices[i+2]].pos;
        if(glm::length(glm::cross(b-a,c-a))<1e-9f) return false;
    }
    return true;
}

TEST_CASE("T029b deterministic branching and attached shoots") {
    for(unsigned slot=0;slot<4;++slot) {
        auto a=grow(5,slot), b=grow(5,slot);
        REQUIRE(a.wood.size()==b.wood.size());
        CHECK(a.wood.size()<=42);
        CHECK(a.shoots.size()<=27*12);
        CHECK(a.wood.front().end!=grow(5,slot+1).wood.front().end);
        for(size_t i=0;i<a.wood.size();++i) {
            const auto& s=a.wood[i];
            CHECK(s.end==b.wood[i].end);
            CHECK(glm::distance(s.start,s.end)>.01f);
            CHECK(s.radius>s.tip);
            CHECK(s.tip>0);
            if(!i) continue;
            REQUIRE(size_t(s.parent)<i);
            CHECK(a.wood[s.parent].end==s.start);
            CHECK(a.wood[s.parent].tip>=s.radius);
        }
        for(const auto& s:a.shoots) {
            REQUIRE(size_t(s.parent)<a.wood.size());
            CHECK(s.start==a.wood[s.parent].end);
            CHECK(s.radius>s.tip);
            CHECK(glm::length(s.end-s.start)>.1f);
        }
    }
}

TEST_CASE("T029b crown LOD keeps forks and leaf stems on surviving shoots") {
    for(unsigned slot=0;slot<4;++slot) {
        auto a=grow(5,slot);
        size_t previous=1000000;
        for(int l=0;l<3;++l) {
            auto mesh=sweep(a,l);
            auto leaf=blade(l);
            auto leaves=foliage(a,l);
            CHECK(valid(mesh));
            CHECK(valid(leaf));
            for(const auto& s:a.wood) {
                if(s.level>1) continue;
                bool found=false;
                for(const auto& v:mesh.vertices)
                    if(std::abs(glm::distance(v.pos,s.end)-s.tip)<.0001f) found=true;
                CHECK(found);
            }
            const size_t cost=mesh.indices.size()+leaf.indices.size()*leaves.size();
            CHECK(cost<previous);
            previous=cost;
            const size_t stride=size_t(1)<<l;
            REQUIRE(leaves.size()==a.shoots.size()/stride*12);
            bool attached=true;
            for(size_t j=0;j<leaves.size();++j) {
                const auto& s=a.shoots[j/12*stride];
                glm::vec3 p=glm::vec3(leaves[j].model[3]);
                const float error=glm::distance(p,s.start)+glm::distance(p,s.end)-glm::distance(s.start,s.end);
                if(!(std::abs(error)<.0001f && glm::determinant(leaves[j].model)>0)) attached=false;
            }
            CHECK(attached);
        }
    }
    const float edges[]={25,60};
    int lod=-1;
    auto update=[&](float d){ return lod=gfx::pickLod(lod,d,edges,2,.1f); };
    CHECK(update(70)==2);
    CHECK(update(58)==2);
    CHECK(update(53)==1);
    CHECK(update(22)==0);
    CHECK(update(26)==0);
    CHECK(update(28)==1);
    CHECK(update(67)==2);
}
} // namespace
