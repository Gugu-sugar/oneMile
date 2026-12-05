#pragma once
// 移植自人之前的作业 dream car（课件 09：双三次 Bézier 曲面片、扫掠）。T016（D060 ⑪）只做了这几处改动：
// 套上 namespace dreamcar（避免和 gfx::Vertex、gfx::Mesh 重名）、拆分文件、改 #include。几何算法一行没改。
#include "gfx/dreamcar/dc_arches.h"
#include "gfx/dreamcar/dc_boolean.h"
namespace dreamcar {
// 从尺寸站位和特征曲线生成控制点，保持左右镜像、相邻段共用位置和切线。
// T018：minN = 每块曲面片每边至少切几段（原作业写死 6；LOD 远档传更小的数）
inline std::vector<Panel> buildCar(int steps,double roofLift,int minN=6){
    std::vector<Panel> panels(7);
    const Vec3 paint{0.035,0.37,0.43};
    const char* names[]={"body-top","body-side-minus","body-side-plus","rear-end","front-end","underbody","canopy"};
    for(int i=0;i<7;++i){panels[i].name=names[i];panels[i].color=i==5?Vec3{0.055,0.065,0.075}:paint;}
    panels[6].color={0.055,0.10,0.14};
    auto add=[&](int index,Patch p,bool flip){auto& panel=panels[index];panel.sources.push_back(p);panel.controls=p;appendMesh(panel.mesh,tessellate(p,std::max(minN,steps/2),flip));};
    auto stations=bodyStations();auto hood=hoodStations();auto roofs=canopyPatches(roofLift);int n=std::max(minN,steps/2);
    const double bands[]={-1,-.58,.58,1};
    for(size_t k=0;k+1<stations.size();++k){auto c=sectionControls(stations,k),hc=sectionControls(hood,k);std::array<Patch,3> tops{};
        for(int band=0;band<3;++band){Patch top{};
            for(int i=0;i<4;++i)for(int j=0;j<4;++j){
                double f=bands[band]+(bands[band+1]-bands[band])*j/3.0;
                double inner=hc[i].height,outer=c[i].height;
                double heights[3][4]={{outer,outer+.06,inner+.00905,inner},{inner,inner-.025,inner-.025,inner},{inner,inner+.00905,outer+.06,outer}};
                top[i][j]={c[i].x,heights[band][j],c[i].width*f};
            }
            tops[band]=top;panels[0].sources.push_back(top);panels[0].controls=top;
            auto shell=splitUpperShell(top,roofs,n);appendMesh(panels[0].mesh,shell.body);appendMesh(panels[6].mesh,shell.roof);
        }
        for(int side:{-1,1}){Patch p{};
            for(int i=0;i<4;++i)for(int j=0;j<4;++j){double t=j/3.0,w=c[i].width;double zs[]={w,w+0.035,w-0.03,w*.94};p[i][j]={c[i].x,c[i].height*(1-t)+design.floor*t,side*zs[j]};}
            add(side<0?1:2,p,side>0);
        }
        for(int band=0;band<3;++band){Patch bottom{};for(int i=0;i<4;++i)for(int j=0;j<4;++j)bottom[i][j]={c[i].x,design.floor,c[i].width*.94*(bands[band]+(bands[band+1]-bands[band])*j/3.0)};add(5,bottom,false);}
        if(k==0||k+2==stations.size()){
            for(int end:{0,3}){if((end==0&&k!=0)||(end==3&&k+2!=stations.size()))continue;
                for(int band=0;band<3;++band){Patch p{};double w=c[end].width;double zs[]={w*.94,w-.03,w+.035,w};
                    for(int i=0;i<4;++i)for(int j=0;j<4;++j){double t=i/3.0,f=bands[band]+(bands[band+1]-bands[band])*j/3.0;
                        p[i][j]={c[end].x,design.floor*(1-t)+tops[band][end][j].y*t,zs[i]*f};
                        if(end==3&&(i==1||i==2))p[i][j].x+=.13*(1-f*f);
                    }
                    add(end==0?3:4,p,end==0);
                }
            }
        }
    }
    panels[6].sources=roofs;panels[6].controls=roofs[7];
    cutWheelArches(panels);
    return panels;
}
}  // namespace dreamcar
