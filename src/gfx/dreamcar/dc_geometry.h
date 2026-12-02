#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace dreamcar {

constexpr double PI=3.14159265358979323846;
struct Vec3 { double x=0,y=0,z=0; };
inline Vec3 operator+(Vec3 a,Vec3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline Vec3 operator-(Vec3 a,Vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline Vec3 operator*(Vec3 a,double s){return {a.x*s,a.y*s,a.z*s};}
inline double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double length(Vec3 a){return std::sqrt(dot(a,a));}
inline Vec3 unit(Vec3 a){const double n=length(a); if(n<1e-12) throw std::runtime_error("Zero normal/direction"); return a*(1/n);}
struct UV {double u=0,v=0;};
struct Vertex {Vec3 p,n; UV uv;};
using Triangle=std::array<Vertex,3>;
struct Mesh {std::vector<Triangle> triangles;};
using Patch=std::array<std::array<Vec3,4>,4>;
inline std::array<double,4> bernstein(double t){double s=1-t;return {s*s*s,3*t*s*s,3*t*t*s,t*t*t};}
inline std::array<double,4> derivative(double t){double s=1-t;return {-3*s*s,3*s*s-6*t*s,6*t*s-3*t*t,3*t*t};}
// 课件 09 PDF 第 6、10 页：双三次曲面及两条切向量叉积。
inline Vertex evaluate(const Patch& p,double u,double v,bool flip=false){
    auto bu=bernstein(u),bv=bernstein(v),du=derivative(u),dv=derivative(v);
    Vec3 point{},tu{},tv{};
    for(int i=0;i<4;++i) for(int j=0;j<4;++j){
        point=point+p[i][j]*(bu[i]*bv[j]);
        tu=tu+p[i][j]*(du[i]*bv[j]); tv=tv+p[i][j]*(bu[i]*dv[j]);
    }
    return {point,unit(cross(tu,tv))*(flip?-1.0:1.0),{u,v}};
}
inline Mesh tessellate(const Patch& p,int steps,bool flip=false){
    Mesh m;
    for(int i=0;i<steps;++i) for(int j=0;j<steps;++j){
        double u=double(i)/steps,v=double(j)/steps,h=1.0/steps;
        auto a=evaluate(p,u,v,flip),b=evaluate(p,u+h,v,flip),c=evaluate(p,u+h,v+h,flip),d=evaluate(p,u,v+h,flip);
        if(flip){m.triangles.push_back({a,c,b});m.triangles.push_back({a,d,c});}
        else {m.triangles.push_back({a,b,c});m.triangles.push_back({a,c,d});}
    }
    return m;
}
struct Panel {std::string name; Patch controls{}; Mesh mesh; Vec3 color;std::vector<Patch> sources;};
}  // namespace dreamcar
