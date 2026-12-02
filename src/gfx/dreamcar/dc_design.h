#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include "gfx/dreamcar/dc_geometry.h"
namespace dreamcar {
// 本作业自行确定的比例，单位是演示单位，不是参考车型的实测尺寸。
struct CarDesign {
    double halfLength=3.0,axle=1.78,wheelY=0.50,wheelRadius=0.50;
    double wheelZ=1.20,archRadius=0.55,floor=0.30;
    double wellInnerZ=1.05;
    double tailHeight=1.02,shoulderHeight=1.15,waistHeight=1.05,noseHeight=0.76;
    double shoulderWidth=1.31,waistWidth=1.16,tipWidth=1.02,roofHeight=1.68;
};
inline const CarDesign design{};
struct Station {double x,height,width;};
inline std::vector<Station> bodyStations(){return {{-design.halfLength,design.tailHeight,design.tipWidth},{-design.axle,design.shoulderHeight,design.shoulderWidth},{0,design.waistHeight,design.waistWidth},{design.axle,design.shoulderHeight,design.shoulderWidth},{design.halfLength,design.noseHeight,design.tipWidth}};}
inline std::vector<Station> hoodStations(){return {{-design.halfLength,.98,design.tipWidth},{-design.axle,1.02,design.shoulderWidth},{0,1.00,design.waistWidth},{design.axle,.94,design.shoulderWidth},{design.halfLength,.67,design.tipWidth}};}
inline std::vector<Station> roofStations(double lift){return {{-2.35,.48,1.00},{-1.55,1.33+lift*.45,.96},{-.78,design.roofHeight+lift,.91},{-.12,design.roofHeight+lift,.91},{1.65,.48,1.06}};}
// 共享端点导数的分段三次 Hermite 曲线，精确转换成 Bézier 手柄。
inline double stationSlope(const std::vector<Station>& s,size_t i,bool width){
    auto value=[&](size_t k){return width?s[k].width:s[k].height;};
    if(i==0)return (value(1)-value(0))/(s[1].x-s[0].x);
    if(i+1==s.size())return (value(i)-value(i-1))/(s[i].x-s[i-1].x);
    double a=(value(i)-value(i-1))/(s[i].x-s[i-1].x),b=(value(i+1)-value(i))/(s[i+1].x-s[i].x);
    return a*b<=0?0:2*a*b/(a+b); // 极值站位切线水平，避免过冲。
}
inline std::array<Station,4> sectionControls(const std::vector<Station>& s,size_t i){
    double dx=s[i+1].x-s[i].x;return {s[i],Station{s[i].x+dx/3,s[i].height+stationSlope(s,i,false)*dx/3,s[i].width+stationSlope(s,i,true)*dx/3},Station{s[i+1].x-dx/3,s[i+1].height-stationSlope(s,i+1,false)*dx/3,s[i+1].width-stationSlope(s,i+1,true)*dx/3},s[i+1]};
}
inline std::vector<Patch> canopyPatches(double lift){
    auto stations=roofStations(lift);std::vector<Patch> out;
    const double bands[]={-1,-.55,.55,1};
    for(size_t k=0;k+1<stations.size();++k){auto c=sectionControls(stations,k);
        for(int band=0;band<3;++band){Patch p{};
            for(int i=0;i<4;++i)for(int j=0;j<4;++j){double h=c[i].height;
                double y[3][4]={{.45,.45+.55*(h-.45),h-.06181818,h-.04},{h-.04,h+.013333333,h+.013333333,h-.04},{h-.04,h-.06181818,.45+.55*(h-.45),.45}};
                p[i][j]={c[i].x,y[band][j],c[i].width*(bands[band]+(bands[band+1]-bands[band])*j/3.0)};
            }out.push_back(p);
        }
    }return out;
}
inline void appendMesh(Mesh& target,const Mesh& source){target.triangles.insert(target.triangles.end(),source.triangles.begin(),source.triangles.end());}
}  // namespace dreamcar
