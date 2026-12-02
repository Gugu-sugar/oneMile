#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include "gfx/dreamcar/dc_design.h"
namespace dreamcar {
// 课件 09 PDF 第 61 页：截面沿路径移动。本版支持 XY 平面中的光滑路径。
struct Sweep {
    Mesh mesh;std::vector<Vec3> path;std::vector<std::vector<Vec3>> sections;
    double radius=0;bool closed=false;Vec3 color;
};
inline Sweep sweepCircle(const std::vector<Vec3>& path,double radius,int sides,bool closed,Vec3 color){
    if(path.size()<3||radius<=0||sides<3)throw std::runtime_error("Invalid sweep parameters");
    Sweep out;out.path=path;out.radius=radius;out.closed=closed;out.color=color;
    std::vector<std::vector<Vertex>> rings;
    const size_t n=path.size();
    for(size_t i=0;i<n;++i){
        Vec3 tangent=unit(path[(i+1<n)?i+1:(closed?0:i)]-path[i>0?i-1:(closed?n-1:0)]);
        Vec3 a=unit(cross(tangent,{0,0,1})),b{0,0,1};
        std::vector<Vertex> ring;std::vector<Vec3> section;
        for(int j=0;j<sides;++j){double angle=2*PI*j/sides;Vec3 normal=a*std::cos(angle)+b*std::sin(angle);Vec3 p=path[i]+normal*radius;ring.push_back({p,normal,{double(i)/n,double(j)/sides}});section.push_back(p);}
        rings.push_back(ring);out.sections.push_back(section);
    }
    for(size_t i=0;i<(closed?n:n-1);++i)for(int j=0;j<sides;++j){
        size_t next=(i+1)%n;int k=(j+1)%sides;
        Vertex a=rings[i][j],b=rings[next][j],c=rings[next][k],d=rings[i][k];
        out.mesh.triangles.push_back({a,b,c});out.mesh.triangles.push_back({a,c,d});
    }
    // 排气管两端保留开口；轮胎路径闭合且截面闭合。
    return out;
}
inline std::vector<Sweep> buildSweeps(){
    std::vector<Sweep> parts;
    for(double x:{-design.axle,design.axle})for(double z:{-design.wheelZ,design.wheelZ}){
        std::vector<Vec3> path;
        for(int i=0;i<64;++i){double t=2*PI*i/64;path.push_back({x+0.38*std::cos(t),design.wheelY+0.38*std::sin(t),z});}
        parts.push_back(sweepCircle(path,0.12,16,true,{0.065,0.073,0.09}));
    }
    for(double z:{-0.55,0.55}){
        std::vector<Vec3> path;std::array<Vec3,4> p{{{-2.55,0.46,z},{-2.75,0.44,z},{-2.92,0.43,z},{-3.06,0.43,z}}};
        for(int i=0;i<=32;++i){auto b=bernstein(i/32.0);Vec3 v{};for(int j=0;j<4;++j)v=v+p[j]*b[j];path.push_back(v);}
        parts.push_back(sweepCircle(path,0.085,16,false,{0.55,0.63,0.70}));
    }
    return parts;
}
}  // namespace dreamcar
