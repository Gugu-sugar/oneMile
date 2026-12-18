#version 450 core
#include "common/color.glsl"
#include "common/pbr.glsl"
#include "common/shadow.glsl"
in vec3 vWorldPos, vNormal, vColor, vLocal;
flat in vec3 vSize, vCenter;
out vec4 fragColor;
uniform vec3 uShop; // 西边界、东边界、正面 z
uniform vec3 uStreet; // x 起止、路心 z
uniform vec2 uWidths; // 路半宽、人行道宽
uniform vec3 uTeal, uOrange;
uniform float uCity, uSample;
uniform vec2 uOrigin;
uniform vec3 uGrid; // 大路宽、小路宽、街区净宽（米）

// 每三个街区重复一次。返回到最近路心的带符号距离和该路半宽。
// 先按路缘间距选街，避免宽路在人行道中线附近抢走窄路的砖缝。
vec2 nearestRoad(float t) {
    float major=uGrid.x, minor=uGrid.y, block=uGrid.z;
    float period=major+2.*minor+3.*block;
    float d=mod(t-.5*major+.5*period,period)-.5*period;
    if(abs(d)<.5*(major+block)) return vec2(d,.5*major);
    return vec2(d-sign(d)*(.5*(major+minor)+block),.5*minor);
}
uniform float uStop,uStonePeriod,uPitSpacing;
layout(binding=10) uniform sampler2D uStone;
uniform float uKind, uGrain, uBay; // 0 地面，1 楼，2 装饰，3 树冠

// 整格给确定的值，格内用平滑三次曲线插值。坐标只来自物体或世界，不随相机游动。
float hash2(vec2 p) {
    vec3 q = fract(vec3(p.xyx)*vec3(.1031,.1030,.0973));
    q += dot(q, q.yzx+33.33);
    return fract((q.x+q.y)*q.z);
}
float field(vec2 p) {
    vec2 i=floor(p), f=fract(p);
    f=f*f*(3.-2.*f);
    return mix(mix(hash2(i),hash2(i+vec2(1,0)),f.x),
               mix(hash2(i+vec2(0,1)),hash2(i+1.),f.x),f.y);
}
// 距边的有符号距离，按像素在表面覆盖的米数展宽过渡。
float band(float d,float px) { return 1.-smoothstep(-px,px,d); }
void paving(vec2 p,vec2 footprint,vec2 gradX,vec2 gradY,float halfRoad,float lengthM,bool sampleArea,bool vertical,inout vec3 base,inout vec3 n,inout float rough) {
    float across=abs(p.y), px=max(footprint.x,footprint.y);
    // 全城沥青沿世界坐标连续采样，标线和人行道才使用沿街坐标。
    vec2 stonePos=uCity>.5 ? vWorldPos.xz-uStreet.xz : p;
    vec2 uvStone=stonePos/uStonePeriod;
    if(vWorldPos.y<.04 && n.y>.5) {
        // 米制贴图先用各向异性 mip 过滤，再按像素覆盖范围淡出坡度。
        vec4 stone=textureGrad(uStone,uvStone,gradX,gradY);
        float weight=(1.-smoothstep(.018,.115,px))*uGrain;
        float grain=(stone.b-.44)*weight;
        float mottling=(field(stonePos*.48)-.5)*.23+(field(stonePos*2.9)-.5)*.15;
        mottling+=(field(stonePos*11.)-.5)*.17*(1.-smoothstep(.04,.18,px));
        float wear=1.-smoothstep(.07,.41,abs(abs(across-.48*halfRoad)-.72));
        float gutter=smoothstep(halfRoad-.62,halfRoad,across);
        base=vec3(.096,.098,.106)*(1.+mottling+1.32*grain-.34*gutter-.062*wear);
        vec2 slope=(stone.rg*2.-1.)*weight*.77;
        n=normalize(vec3(slope.x,1.,slope.y));
        rough=clamp(.81+weight*(stone.a-.81)-.08*wear,.51,1.);
        // 周期 5 米的中心虚线，路口两端各留空，标线与路面共享遮挡。
        float dash=band(abs(mod(p.x,5.)-2.5)-1.23,footprint.x);
        float paint=dash*band(across-.056,footprint.y);
        float endDistance=min(p.x,lengthM-p.x);
        paint*=smoothstep(4.,5.,endDistance);
        float span=clamp(uStop-.25,0.,2.5);
        float crossing=band(abs(endDistance-span*.5)-span*.5,footprint.x)*step(.6,span);
        crossing*=band(abs(mod(p.y,.86)-.43)-.24,footprint.y);
        paint=max(paint,crossing*band(across-halfRoad+.52,footprint.y));
        if(lengthM<=0.) paint=0.;
        base=mix(base,vec3(.75,.71,.60)*(.91+grain*.32),paint);
    } else if(vWorldPos.y<.18) {
        bool curb=across<halfRoad+.24;
        vec2 tile=curb?vec2(.90,.24):vec2(.72,.48);
        vec2 uv=vec2(p.x,across-halfRoad-(curb?0.:.24))/tile;
        if(!curb) uv.x+=.5*mod(floor(uv.y),2.);
        vec2 edge=(.5-abs(fract(uv)-.5))*tile;
        float fine=1.-smoothstep(.018,.095,px);
        float chip=field(p*26.);
        float seam=min(edge.x,edge.y)-.005-fine*.009*smoothstep(.53,.9,chip);
        float gap=band(seam,px)*fine;
        vec2 bevel=(1.-smoothstep(vec2(.004),vec2(.023),edge))*sign(fract(uv)-.5)*fine;
        if(n.y>.5) n=normalize(vec3(bevel.x*.34,1.,bevel.y*sign(p.y)*.34));
        float tone=1.+(.24*hash2(floor(uv))-.12)*(1.-smoothstep(.14,.5,px));
        tone+=.17*(chip-.5)*fine+.10*(field(p*4.)-.5);
        base=(curb?vec3(.52,.50,.44):vec3(.39,.355,.30))*tone*(1.-.69*gap);
        rough=.77+.15*gap;
        // 到最近树池边界、门面线段的距离决定接触暗部。
        if(vertical && n.y>.5) n=n.zyx;
        if(sampleArea && uPitSpacing>0. && uWidths.y>=2.) {
            float offset=p.y<0.?8.:11.;
            float last=floor((uStreet.y-uStreet.x-5.001-offset)/uPitSpacing);
            float cx=offset+clamp(round((p.x-offset)/uPitSpacing),0.,max(0.,last))*uPitSpacing;
            vec2 dist=abs(vec2(p.x-cx,across-uWidths.x-uWidths.y+.48))-vec2(.56,.45);
            float pit=length(max(dist,vec2(0.)));
            float wall=length(vec2(max(0.,max(uShop.x-vWorldPos.x,vWorldPos.x-uShop.y)),vWorldPos.z-uShop.z));
            base*=.62+.38*smoothstep(.0,.25,min(pit,wall));
        }
    }
}

void facade(bool ordinary,inout vec3 base,inout float rough) {
    bool front=abs(vNormal.z)>abs(vNormal.x);
    float width=front?vSize.x:vSize.z;
    float x=((front?vLocal.x:vLocal.z)+.5)*width;
    float y=vWorldPos.y;
    float style=hash2(vCenter.xz+vColor.rg*17.);
    float bay=width/max(1.,round(width/(uBay*(ordinary?.79+.56*style:1.))));
    float storey=max(2.6,(vSize.y-4.)/max(1.,round((vSize.y-4.)/3.)));
    float dx=abs(mod(x,bay)-bay*.5);
    float dy=mod(y-4.,storey);
    float px=clamp(max(fwidth(x),fwidth(y)),.003,.22);
    float id=hash2(vec2(floor(x/bay),floor((y-4.)/storey))+vCenter.xz);
    float block=hash2(floor(vCenter.xz));
    vec3 wall=mix(vec3(.75,.66,.51),vec3(.46,.55,.58),block);
    if(ordinary) wall=mix(wall,vColor,.47);
    float seam=band(min(abs(mod(x,.6)-.3),abs(mod(y,.32)-.16))-.005,px);
    base=wall*(.96-.22*seam+.06*field(vec2(x,y)*2.));
    rough=.78;
    bool shop=y<4.;
    float frame=shop?max(dx-bay*.46,abs(y-1.52)-1.21):max(dx-bay*.31,abs(dy-1.46)-.89);
    if(ordinary && !shop) frame=max(dx-bay*(.22+.18*style),abs(dy-1.46)-(.68+.39*block));
    vec3 trim=shop?vec3(.095,.078,.064):vec3(.48,.43,.37);
    base=mix(base,trim,band(frame-.085,px));
    // 玻璃保留环境镜面反射，逐窗改变内侧明暗。细框与横梁在同一平面计算。
    float pane=band(frame,px)*(1.-band(dx-.033,px))*(1.-band(abs((shop?y:dy)-2.02)-.035,px));
    vec3 glass=mix(vec3(.022,.054,.084),vec3(.18,.32,.41),id);
    if(shop) {
        // 背板和展示架用偏移采样模拟浅层橱窗，透视偏移限制在单个开间内。
        vec3 eye=normalize(uCamPos-vWorldPos);
        float u=x-.36*(front?eye.x:eye.z);
        float h=y-.36*eye.y;
        glass=mix(vec3(.018,.046,.053),vec3(.15,.074,.032),id);
        glass*=.55+.55*smoothstep(.1,1.9,h);
        float shelves=band(abs(mod(h,.46)-.23)-.025,px)*band(h-1.37,px);
        float goods=band(abs(mod(u,.21)-.105)-.081,px)*band(abs(mod(h,.46)-.35)-.09,px);
        float item=hash2(floor(vec2(u/.21,h/.46)));
        glass+=vec3(.39,.20,.072)*(shelves+goods*item*band(h-1.36,px));
        float light=band(length(vec2(mod(u,bay)-bay*.5,h-2.22))-.13,px);
        glass+=vec3(2.5,1.4,.45)*light;
        glass*=1.-.57*band(y-.53,px);
    }
    base=mix(base,glass,pane);
    rough=mix(rough,.18,pane);
    if(shop && y>2.83) {
        vec3 signColor=srgbToLinear(vCenter.z<uStreet.z?uTeal:uOrange);
        base=mix(signColor,vec3(.10,.055,.028),step(.58,block)*.65);
        if(ordinary) signColor=mix(vec3(.025,.12,.14),vec3(.39,.083,.035),style);
        if(ordinary) base=mix(signColor,wall,step(.68,block)*.69);
        // 简化的太阳与横纹店标
        vec2 logo=vec2(dx,y-3.48);
        float icon=band(abs(length(logo)-.21)-.04,px);
        if(id>.55) icon=band(max(dx-.19,abs(logo.y)-.14),px);
        icon=max(icon,band(max(abs(dx-.63)-.25,abs(abs(logo.y)-.071)-.024),px));
        base=mix(base,vec3(.98,.84,.52),icon*(ordinary?step(.54,style):1.));
    }
    if(!shop) {
        float sill=band(max(dx-bay*.35,abs(dy-.47)-.065),px);
        base=mix(base,wall*1.18,sill);
        base*=1.-.31*band(abs(dy-.32)-.065,px);
        if(ordinary && style<.33) base*=1.-.36*band(dx-bay*.42,px);
    }
    if(ordinary) {
        base*=.55+.45*smoothstep(.15,.67,y);
        // 远处一个像素覆盖多个窗框时，淡出高频细节。
        float fade=smoothstep(55.,128.,distance(uCamPos,vWorldPos));
        base=mix(base,wall*.72,fade);
        rough=mix(rough,.8,fade);
    }
}
// T029a：面向 -Z 的墙，从街上看向 +Z 时屏幕向右为世界 -X。
// 字形从上向下排，先还原观察者眼中的局部坐标，再索引 4×2 遮罩。
uniform float uLetters, uCounterX;
layout(binding=9) uniform sampler2D uShopText;
float lettering(vec2 uv,bool blade) {
    if(uLetters<.5) {
        vec2 q=uv-.5;
        float bowl=step(length(q),.29)*step(0.,q.y);
        return max(bowl,step(abs(q.x+q.y*.53),.025)*step(q.y,0.));
    }
    vec2 a=blade?vec2(uv.y*2.,uv.x):vec2(uv.x*4.,uv.y);
    float cell=floor(a.x);
    vec2 p=blade?vec2(a.y,fract(a.x)):vec2(fract(a.x),a.y);
    vec2 atlas=(vec2(cell+(blade?2.:0.),0.)+p)/vec2(4.,2.);
    // 显式梯度避开分格取小数时的跳变。
    vec2 grad=blade?vec2(uv.x*.25,uv.y):vec2(uv.x,uv.y*.5);
    float ink=textureGrad(uShopText,atlas,dFdx(grad),dFdy(grad)).r;
    return all(lessThan(abs(uv-.5),vec2(.5)))?smoothstep(.18,.68,ink):0.;
}
void main() {
    if(uKind==1. && uShop.y>uShop.x && vNormal.z<0. &&
       abs(vWorldPos.z-uShop.z)<.002 && abs(vCenter.x-(uShop.x+uShop.y)*.5)<.002 &&
       vWorldPos.y<4.) discard; // 阴影和主画面共享门面开口，室内另有封闭背墙
    // 树叶用弯曲的实体轮廓，主视角与深度 pass 共用同一组顶点。
    if(uShadowPass>.5) return;
    vec3 n=normalize(vNormal), v=normalize(uCamPos-vWorldPos);
    vec3 base=vColor;
    float rough=uRoughness;
    vec2 p=vWorldPos.xz-uStreet.xz;
    vec2 footprint=max(fwidth(p),vec2(.001));
    vec3 glow=vec3(0.);
    if(uKind==16.) {
        vec2 soil=vLocal.xz*vSize.xz;
        vec2 q=soil+vCenter.xz;
        float px=max(footprint.x,footprint.y);
        float fine=1.-smoothstep(.01,.06,px);
        float edge=min(.465-abs(soil.x),.357-abs(soil.y));
        float occ=smoothstep(.0,.095,min(edge,length(soil)-.145));
        base*=.55+.62*occ+.46*(field(q*13.)-.5)+fine*.48*(field(q*76.)-.5);
        // 在土面内散落几片枯叶，以树位决定方向与颜色。
        float r=hash2(floor(q*5.));
        vec2 axis=vec2(cos(r*41.),sin(r*41.));
        vec2 leaf=fract(q*5.)-.5;
        float d=length(vec2(dot(leaf,axis),2.4*dot(leaf,vec2(-axis.y,axis.x))));
        float cover=band(d-.33,max(.01,5.*px))*fine*step(.62,r);
        base=mix(base,mix(vec3(.17,.09,.017),vec3(.56,.24,.04),r),cover*occ);
        rough=.93;
    } else if(uKind==14.) {
        // 树皮的长纹沿树干伸展，像素覆盖多个纹理单元时淡出。
        vec2 bark=vec2(vLocal.x*.8+vLocal.z*.6,vLocal.y);
        float f=1.-smoothstep(.3,1.4,fwidth(bark.x)*42.);
        float grain=field(bark*vec2(42.,4.)+field(bark*5.));
        base*=mix(1.,.62+.82*grain,f)*mix(.65,1.12,smoothstep(0.,1.6,vLocal.y));
        rough=.94;
    } else if(uKind>=5.) {
        rough=.68;
        // 灯罩下的暖色漫反射近似，限制在取餐窗范围，避免把住宅也照亮。
        float windowX=vWorldPos.x-uCounterX;
        float falloff=(1.-smoothstep(2.6,3.6,abs(windowX)))*(1.-smoothstep(.55,1.45,abs(vWorldPos.y-1.83)));
        vec2 face=vec2(vWorldPos.x,vWorldPos.y);
        // 木作竖纹与柜台背后的暖光。灯光只落在室内，窗外的格栅保持深色。
        if(uKind==5. && vColor.r>vColor.g*1.8) {
            float grain=field(face*vec2(29.,2.)+field(face*2.));
            base*=.76+.39*grain;
            base*=.86+.14*smoothstep(.0,.065,fract(face.x*3.));
        }
        float inside=smoothstep(-.12,.3,vWorldPos.z-uShop.z);
        float lightPool=.45+.55*pow(.5+.5*cos((face.x-uCounterX)*2.1),2.);
        glow=base*vec3(.84,.55,.27)*falloff*lightPool*(.25+.75*inside);
        if(uKind==5. && vSize.z<.3 && vLocal.y<-.35) base*=.91;
        if(uKind==15.) {
            // 23 道卷帘缝按屏幕覆盖率过滤，避免亚像素缝隙形成移动的波纹。
            float t=(vLocal.y+.5)*23.;
            float width=max(.001,fwidth(t));
            float groove=band(abs(fract(t+.5)-.5)-.07,.52*width);
            groove=mix(groove,.14,smoothstep(.32,.82,width));
            base*=1.-.55*groove;
            rough=.57;
        } else if(uKind==6.) {
            rough=.14;
            vec2 q=vLocal.xy;
            float period=q.y*19.;
            float px=max(.04,fwidth(period));
            float blinds=mix(band(abs(fract(period)-.5)-.18,.55*px),.36,smoothstep(.35,.87,px));
            base*=.55+.45*smoothstep(-.4,.4,q.y);
            float sky=smoothstep(-.1,.1,q.x-.38*q.y+.06);
            glow=vec3(.085,.15,.22)*(.1+sky*.5+.13*blinds);
            if(vCenter.y>4. && hash2(floor(vCenter.xz))>.53)
                glow=mix(glow,vec3(.25,.145,.062)*(.62+.38*blinds),.64);
        } else if(uKind==7.) {
            glow=vec3(4.,1.74,.48);
        } else if(uKind==8. || uKind==9.) {
            bool blade=uKind==9.;
            vec2 uv=vec2(blade?-sign(n.x)*vLocal.z:-vLocal.x,.0-vLocal.y);
            if(!blade) uv.x*=1.82;
            float letters=lettering(uv+.5,blade);
            if(blade?abs(n.x)>.9:n.z<-.9) {
                glow=mix(vec3(.62,.076,.008),vec3(4.,3.15,1.88),letters);
                if(!blade && abs(uv.x)>.53 && abs(uv.x)<.66 && abs(abs(uv.y)-.05)<.018)
                    glow=vec3(2.,1.25,.36);
            }
        } else if(uKind==10.) {
            base*=mix(.66,1.2,smoothstep(.45,.55,fract(vWorldPos.x*2.8)));
            glow=base*.38;
        } else if(uKind==11.) {
            vec2 q=vec2(-vLocal.x,-vLocal.y)+.5;
            float glyph=uLetters>.5 ? texture(uShopText,vec2(q.x,(q.y+1.)*.5)).r : 0.;
            base*=1.-glyph*.93;
            glow=base*.83;
        } else if(uKind==13. && n.z<-.9) {
            vec2 q=vec2(-vLocal.x,-vLocal.y);
            float border=step(.44,max(abs(q.x),abs(q.y)));
            float header=band(abs(q.y+.33)-.064,.016);
            float rowWidth=max(.03,fwidth(q.y)*9.);
            float lines=band(abs(fract(q.y*9.)-.72)-.22,rowWidth*.5);
            float rows=mix(lines,.44,smoothstep(.32,.84,rowWidth))*step(abs(q.x),.34)*step(-.19,q.y)*step(q.y,.37);
            vec3 paper=mix(vec3(.91,.69,.4),vec3(.56,.043,.009),max(header,border));
            glow=mix(paper,vec3(.09,.028,.012),rows)*.65;
            base=paper*.25;
        } else if(uKind==12. && n.z<-.9) {
            vec2 q=vec2(vLocal.x*1.51-.18,vLocal.y);
            if(length(q)<.42) base*=.18+.48*step(.54,fract(length(q)*18.));
            if(q.x<-.41 && abs(q.y)<.32) base*=.32+.42*step(.5,fract(q.y*15.));
        }
    } else if(uKind<.5) {
        vec2 gradX=dFdx(p)/uStonePeriod,gradY=dFdy(p)/uStonePeriod;
        bool local=uSample>.5 && p.x>=0. && vWorldPos.x<=uStreet.y && abs(p.y)<uWidths.x+uWidths.y+7.;
        if(vSize.y>.9) {
            base*=.88+.16*field(vWorldPos.xz*.33);
        } else if(local) {
            paving(p,footprint,gradX,gradY,uWidths.x,uStreet.y-uStreet.x,true,false,base,n,rough);
        } else if(uCity>.5) {
            vec2 rx=nearestRoad(vWorldPos.x-uOrigin.x), rz=nearestRoad(vWorldPos.z-uOrigin.y);
            vec2 d=abs(vec2(rx.x,rz.x))-vec2(rx.y,rz.y);
            bool vertical=d.x<d.y;
            vec2 road=vertical?rx:rz;
            float along=vertical?d.y:d.x;
            // 路口没有中心线或横道，路段两端用到最近路缘的距离定位横道。
            float len=max(d.x,d.y)<0. ? 0. : uGrid.z;
            float x=vertical?vWorldPos.z:vWorldPos.x;
            if(vWorldPos.y<.04) x=(vertical?rz.x:rx.x)<0.?len-along:along;
            paving(vec2(x,road.x),vertical?footprint.yx:footprint,gradX,gradY,road.y,len,false,vertical,base,n,rough);
        }
    } else if(uKind<1.5) {
        float edge=abs(vCenter.z-uStreet.z)-vSize.z*.5;
        bool local=uSample>1.5 && vCenter.x>=uStreet.x && vCenter.x<=uStreet.y && edge<=uWidths.x+uWidths.y+8.;
        if((local || uCity>.5) && abs(n.y)<.5) facade(!local,base,rough);
    } else if(uKind==4.) {
        // 路缘斜板的局部 Z 轴沿街，厚 2 cm。避免把减速带等事件当作砖石。
        bool local=uSample>.5 && p.x>=0. && vWorldPos.x<=uStreet.y && abs(abs(p.y)-uWidths.x)<.8;
        bool vertical=abs(n.x)>abs(n.z);
        vec2 road=nearestRoad(vertical?vWorldPos.x-uOrigin.x:vWorldPos.z-uOrigin.y);
        if(((local && abs(n.z)>.01) || (uCity>.5 && abs(abs(road.x)-road.y)<.8)) &&
           abs(vSize.y-.02)<.001 && vSize.z>5.) {
            float x=local?p.x:(vertical?vWorldPos.z:vWorldPos.x);
            float px=vertical?footprint.y:footprint.x;
            float gap=band(abs(mod(x+.45,.9)-.45)-.009,px);
            base=vec3(.40,.38,.33)*(.94+.09*hash2(vec2(floor(x/.9),0.))-.52*gap);
            rough=.86;
        }
    } else if(uKind==3.) {
        // 双面受光，叶柄偏深。主叶脉在投影太细时消退。
        if(dot(n,v)<0.) n=-n;
        float vein=(1.-smoothstep(.008,.035,abs(vLocal.x)))*(1.-smoothstep(.02,.14,fwidth(vLocal.x)));
        base*=.84+.31*vLocal.y+.35*vein;
        rough=.9;
    } else if(vSize.x>2. && vCenter.y<3.) {
        base*=mix(.84,1.1,step(.5,fract(vWorldPos.x*2.)));
    }
    float shadow=sunShadow(vWorldPos,n,uLightDir);
    if(uKind==3.) {
        // 对着太阳的叶背透出偏黄绿色，建筑投影内不添加直射光。
        float back=max(0.,-dot(n,uLightDir));
        vec3 sky=uIblOn>.5 ? iblDesaturate(texture(uIrradianceMap,vec3(0.,1.,0.)).rgb)*uIblDiffuse : uAmbientSky;
        // 仰视树冠时，叶背还能接到从上半球穿过叶肉的环境光。
        glow+=base*vec3(1.12,1.,.62)*(uSunColor*(.24*back*shadow)+sky*(.36+.44*max(-n.y,0.)));
    }
    vec3 color=shadePbr(base,rough,uMetallic,n,v,shadow);
    fragColor=vec4(applyFog(color+glow,vWorldPos),1.);
}
