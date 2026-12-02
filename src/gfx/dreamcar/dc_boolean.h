#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include <map>
#include "gfx/dreamcar/dc_geometry.h"
namespace dreamcar {
// 专用于同一 xz 三角网格上的两个高度场。不是任意网格的通用 CSG 库。
// 每对三角面的高度差是线性的；按零交线分割，保留两个实体并集的外壳。

struct TopSplit {Mesh body,roof;size_t intersections=0;};
inline TopSplit splitUpperShell(const Patch& body,const std::vector<Patch>& roofs,int steps){
    struct Pair {Vertex body,roof;double difference;};
    std::vector<Pair> points;
    auto coordinate=[](const Patch& p,double x,double z){
        double a=0,b=1;
        for(int k=0;k<44;++k){double t=(a+b)/2;auto weights=bernstein(t);double px=0;for(int i=0;i<4;++i)px+=p[i][0].x*weights[i];if(px<x)a=t;else b=t;}
        double u=(a+b)/2;a=0;b=1;
        for(int k=0;k<44;++k){double v=(a+b)/2;if(evaluate(p,u,v,true).p.z<z)a=v;else b=v;}
        return evaluate(p,u,(a+b)/2,true);
    };
    for(int i=0;i<=steps;++i)for(int j=0;j<=steps;++j){
        Vertex b=evaluate(body,double(i)/steps,double(j)/steps,true);
        Vertex r{{b.p.x,.45,b.p.z},{0,1,0},{}};
        for(const auto& candidate:roofs){
            if(b.p.x<candidate[0][0].x-1e-9||b.p.x>candidate[3][0].x+1e-9)continue;
            double u=std::clamp((b.p.x-candidate[0][0].x)/(candidate[3][0].x-candidate[0][0].x),0.0,1.0);
            double lo=evaluate(candidate,u,0,true).p.z,hi=evaluate(candidate,u,1,true).p.z;
            if(b.p.z<lo-1e-9||b.p.z>hi+1e-9)continue;r=coordinate(candidate,b.p.x,b.p.z);r.p.x=b.p.x;r.p.z=b.p.z;break;
        }
        points.push_back({b,r,r.p.y-b.p.y});
    }
    TopSplit result;
    std::map<std::pair<int,int>,Pair> edges;
    auto cut=[&](int i,int j)->Pair {
        if(i>j)std::swap(i,j);auto key=std::make_pair(i,j);auto found=edges.find(key);if(found!=edges.end())return found->second;
        auto a=points[i],b=points[j];double t=a.difference/(a.difference-b.difference);
        auto lerp=[&](Vertex x,Vertex y){return Vertex{x.p*(1-t)+y.p*t,unit(x.n*(1-t)+y.n*t),{x.uv.u*(1-t)+y.uv.u*t,x.uv.v*(1-t)+y.uv.v*t}};};
        Pair p{lerp(a.body,b.body),lerp(a.roof,b.roof),0};
        p.roof.p=p.body.p; // 共用同一个交点，避免各自近似交线留下裂缝。
        edges.emplace(key,p);return p;
    };
    auto emit=[&](std::array<int,3> tri,bool roofPart){
        std::vector<Vertex> polygon;
        for(int k=0;k<3;++k){int a=tri[k],b=tri[(k+1)%3];
            bool inside=roofPart?points[a].difference>0:points[a].difference<=0;
            bool next=roofPart?points[b].difference>0:points[b].difference<=0;
            if(inside)polygon.push_back(roofPart?points[a].roof:points[a].body);
            if(inside!=next){Pair p=cut(a,b);polygon.push_back(roofPart?p.roof:p.body);}
        }
        auto& target=roofPart?result.roof:result.body;
        for(size_t k=1;k+1<polygon.size();++k){Triangle t{polygon[0],polygon[k],polygon[k+1]};if(length(cross(t[1].p-t[0].p,t[2].p-t[0].p))>1e-12)target.triangles.push_back(t);}
    };
    for(int i=0;i<steps;++i)for(int j=0;j<steps;++j){
        int a=i*(steps+1)+j,b=a+steps+1,c=b+1,d=a+1;
        for(auto triangle:{std::array<int,3>{a,c,b},std::array<int,3>{a,d,c}}){emit(triangle,false);emit(triangle,true);}
    }
    result.intersections=edges.size();return result;
}
}  // namespace dreamcar
