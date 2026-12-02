#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include "gfx/dreamcar/dc_design.h"
namespace dreamcar {
// 独立左右轮罩：先按内壁 z 平面分区，再裁轮轴圆柱；保留中央机盖/底板。
inline void cutWheelArches(std::vector<Panel>& panels){
    Mesh wells;
    const int baseSteps=static_cast<int>(std::llround(std::sqrt(double(panels[2].mesh.triangles.size())/(2*panels[2].sources.size()))));
    for(double axle:{-design.axle,design.axle}){
        auto field=[&](Vec3 p){
            auto raw=[&](double x){double dx=x-axle,dy=p.y-design.wheelY;return dx*dx+dy*dy-design.archRadius*design.archRadius;};
            // 底板使用原始纵向采样上的同一分段线性场；前一轮罩的分割不能改变后一轮罩交线。
            if(std::abs(p.y-design.floor)<1e-8){auto stations=bodyStations();for(size_t k=0;k+1<stations.size();++k)if(p.x<=stations[k+1].x+1e-9){
                double dx=(stations[k+1].x-stations[k].x)/baseSteps;int i=std::clamp(static_cast<int>(std::floor((p.x-stations[k].x)/dx)),0,baseSteps-1);
                double a=stations[k].x+i*dx,b=a+dx,t=(p.x-a)/dx;return raw(a)*(1-t)+raw(b)*t;}}
            return raw(p.x);
        };
        struct Sample {Vertex vertex;double f;bool circleCut=false;};
        auto lerp=[](Sample a,Sample b,double t){return Sample{{a.vertex.p*(1-t)+b.vertex.p*t,unit(a.vertex.n*(1-t)+b.vertex.n*t),{a.vertex.uv.u*(1-t)+b.vertex.uv.u*t,a.vertex.uv.v*(1-t)+b.vertex.uv.v*t}},a.f*(1-t)+b.f*t,false};};
        auto clipZ=[&](std::vector<Sample> polygon,int side){std::vector<Sample> out;
            for(size_t i=0;i<polygon.size();++i){auto a=polygon[i],b=polygon[(i+1)%polygon.size()];double fa=side*a.vertex.p.z-design.wellInnerZ,fb=side*b.vertex.p.z-design.wellInnerZ;
                if(fa>=0)out.push_back(a);if((fa>=0)!=(fb>=0)){auto v=lerp(a,b,fa/(fa-fb));v.vertex.p.z=side*design.wellInnerZ;out.push_back(v);}}
            return out;};
        auto central=[&](std::vector<Sample> polygon){
            for(int side:{-1,1}){std::vector<Sample> out;for(size_t i=0;i<polygon.size();++i){auto a=polygon[i],b=polygon[(i+1)%polygon.size()];double fa=design.wellInnerZ-side*a.vertex.p.z,fb=design.wellInnerZ-side*b.vertex.p.z;
                if(fa>=0)out.push_back(a);if((fa>=0)!=(fb>=0)){auto v=lerp(a,b,fa/(fa-fb));v.vertex.p.z=side*design.wellInnerZ;out.push_back(v);}}polygon=std::move(out);}return polygon;};
        std::vector<std::pair<Vec3,Vec3>> gaps;std::vector<Vec3> floorCuts;std::array<std::vector<Vec3>,2> bottomPoints;
        auto emitPoly=[](Mesh& mesh,const std::vector<Sample>& polygon){for(size_t k=1;k+1<polygon.size();++k){Triangle t{polygon[0].vertex,polygon[k].vertex,polygon[k+1].vertex};if(length(cross(t[1].p-t[0].p,t[2].p-t[0].p))>1e-12)mesh.triangles.push_back(t);}};
        for(size_t index=0;index<panels.size();++index){Mesh clipped;
            for(auto tri:panels[index].mesh.triangles){std::vector<Sample> source;for(auto v:tri)source.push_back({v,field(v.p),false});
                auto core=central(source);
                // 中央实体也按同一条圆柱交线分段，但两边都保留，避免轮舱内壁的 T 接。
                for(int keep:{-1,1}){std::vector<Sample> split;
                    for(size_t k=0;k<core.size();++k){auto a=core[k],b=core[(k+1)%core.size()];bool in=keep*a.f>=0,next=keep*b.f>=0;
                        if(in)split.push_back(a);if(in!=next){auto v=lerp(a,b,a.f/(a.f-b.f));v.f=0;split.push_back(v);}}
                    emitPoly(clipped,split);
                }
                for(int side:{-1,1}){auto candidate=clipZ(source,side);std::vector<Sample> polygon;
                    if(index==5)for(auto v:candidate)if(std::abs(side*v.vertex.p.z-design.wellInnerZ)<1e-9&&v.f<1e-9)bottomPoints[side>0?1:0].push_back(v.vertex.p);
                    for(size_t k=0;k<candidate.size();++k){auto a=candidate[k],b=candidate[(k+1)%candidate.size()];bool in=a.f>=0,next=b.f>=0;
                        if(in)polygon.push_back(a);if(in!=next){auto v=lerp(a,b,a.f/(a.f-b.f));v.f=0;v.circleCut=true;polygon.push_back(v);}}
                    emitPoly(clipped,polygon);
                    if(index==5)for(auto v:polygon)if(v.circleCut){floorCuts.push_back(v.vertex.p);if(std::abs(side*v.vertex.p.z-design.wellInnerZ)<1e-8)bottomPoints[side>0?1:0].push_back(v.vertex.p);}
                    if(index==2&&side==1)for(size_t k=0;k<polygon.size();++k){auto a=polygon[k],b=polygon[(k+1)%polygon.size()];if(a.circleCut&&b.circleCut)gaps.push_back({a.vertex.p,b.vertex.p});}
                }
            }panels[index].mesh=std::move(clipped);
        }
        auto cylinderVertex=[&](Vec3 v){return Vertex{v,unit(Vec3{axle-v.x,design.wheelY-v.y,0}),{}};};
        auto emit=[&](int side,Vec3 a,Vec3 b,Vec3 c){if(length(cross(b-a,c-a))<=1e-12)return;
            if(side<0)std::swap(b,c);wells.triangles.push_back({cylinderVertex(a),cylinderVertex(b),cylinderVertex(c)});};
        auto chain=[&](Vec3 p,bool descending,int side){std::vector<Vec3> out;for(auto q:floorCuts)if(std::abs(q.x-p.x)<1e-7&&side*q.z>=design.wellInnerZ-1e-8)out.push_back(q);
            out.push_back(p);out.push_back({p.x,p.y,side*design.wellInnerZ});std::sort(out.begin(),out.end(),[&](Vec3 a,Vec3 b){return descending?a.z>b.z:a.z<b.z;});out.erase(std::unique(out.begin(),out.end(),[](Vec3 a,Vec3 b){return length(a-b)<1e-9;}),out.end());return out;};
        std::vector<Vec3> arc;
        for(auto edge:gaps){
            arc.push_back({edge.first.x,edge.first.y,design.wellInnerZ});arc.push_back({edge.second.x,edge.second.y,design.wellInnerZ});
            for(int side:{-1,1}){Vec3 p=edge.first,q=edge.second;p.z*=side;q.z*=side;Vec3 pi{p.x,p.y,side*design.wellInnerZ},qi{q.x,q.y,side*design.wellInnerZ};
                if(std::abs(p.y-design.floor)<1e-8){auto c=chain(p,side>0,side);for(size_t i=0;i+1<c.size();++i)emit(side,q,c[i],c[i+1]);}else emit(side,q,p,pi);
                if(std::abs(q.y-design.floor)<1e-8){auto c=chain(q,side<0,side);for(size_t i=0;i+1<c.size();++i)emit(side,pi,c[i],c[i+1]);}else emit(side,q,pi,qi);
            }
        }
        auto angle=[&](Vec3 p){double a=std::atan2(p.y-design.wheelY,p.x-axle);return a<-PI/2?a+2*PI:a;};
        std::sort(arc.begin(),arc.end(),[&](Vec3 a,Vec3 b){return angle(a)<angle(b);});arc.erase(std::unique(arc.begin(),arc.end(),[](Vec3 a,Vec3 b){return length(a-b)<1e-9;}),arc.end());
        if(arc.size()<3)throw std::runtime_error("Wheel well arc missing");double left=arc.back().x,right=arc.front().x;
        for(int side:{-1,1}){auto bottom=bottomPoints[side>0?1:0];std::sort(bottom.begin(),bottom.end(),[](Vec3 a,Vec3 b){return a.x<b.x;});bottom.erase(std::unique(bottom.begin(),bottom.end(),[](Vec3 a,Vec3 b){return length(a-b)<1e-9;}),bottom.end());
            auto polygon=arc;for(auto& p:polygon)p.z*=side;for(auto p:bottom)if(p.x>left+1e-8&&p.x<right-1e-8)polygon.push_back(p);
            for(size_t i=0;i<polygon.size();++i){Vec3 a{axle,design.wheelY,side*design.wellInnerZ},b=polygon[i],c=polygon[(i+1)%polygon.size()];if(side<0)std::swap(b,c);
                if(length(cross(b-a,c-a))<1e-12)continue;Vec3 normal{0,0,static_cast<double>(side)};wells.triangles.push_back({Vertex{a,normal,{}},Vertex{b,normal,{}},Vertex{c,normal,{}}});
            }
        }
    }
    Panel p;p.name="wheel-wells";p.color={.045,.055,.065};p.mesh=std::move(wells);panels.push_back(std::move(p));
}
}  // namespace dreamcar
