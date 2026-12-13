#include "ui/phone_ui.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include "core/tuning.h"
#include "core/paths.h"

namespace ui {
namespace {
ImVec2 point(float x, float y) { return ImVec2(x, y); }
ImVec2 point(glm::dvec2 p) { return ImVec2(static_cast<float>(p.x), static_cast<float>(p.y)); }
PhoneRect insetRect(PhoneRect r, float p) { return {r.x + p, r.y + p, std::max(0.f, r.w - 2*p), std::max(0.f, r.h - 2*p)}; }
ImU32 tuningColor(const char* key) {
    const auto c = core::Tuning::instance().color(key);
    return ImGui::ColorConvertFloat4ToU32(ImVec4(static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2]), 1));
}
struct Colors {
    ImU32 shell = tuningColor("phone.shell"), background = tuningColor("phone.background"), surface = tuningColor("phone.surface");
    ImU32 ink = tuningColor("phone.ink"), muted = tuningColor("phone.muted"), line = tuningColor("phone.line");
    ImU32 accent = tuningColor("phone.accent"), route = tuningColor("phone.route"), block = tuningColor("phone.block");
    ImU32 building = tuningColor("phone.building"), road = tuningColor("phone.road"), warning = tuningColor("phone.warning");
    ImU32 danger = tuningColor("phone.danger");
};
void fill(ImDrawList* dl, PhoneRect r, ImU32 color, float radius = 0) {
    dl->AddRectFilled(point(r.x,r.y), point(r.x+r.w,r.y+r.h), color, radius);
}
void outline(ImDrawList* dl, PhoneRect r, ImU32 color, float radius = 0, float thickness = 1) {
    dl->AddRect(point(r.x,r.y), point(r.x+r.w,r.y+r.h), color, radius, thickness);
}
std::string formatted(const char* format, double value) { char b[64]; std::snprintf(b,sizeof(b),format,value); return b; }
std::string duration(double seconds) {
    const int s = static_cast<int>(std::ceil(std::clamp(std::abs(seconds) - 1e-6, 0.0, 599999.0)));
    char b[32]; std::snprintf(b,sizeof(b),"%02d:%02d",s/60,s%60); return b;
}
bool intersects(const ride::Rect2& bounds, glm::dvec2 center, double span) {
    return bounds.max.x >= center.x-span*.5 && bounds.min.x <= center.x+span*.5 &&
           bounds.max.y >= center.y-span*.5 && bounds.min.y <= center.y+span*.5;
}
// 以网页屏幕左上角为原点，使用 566×300 的设计坐标，绘制与点击共用变换。
struct PhonePainter {
    ImDrawList* dl;
    const PhoneLayout& layout;
    PhoneState& state;
    const Colors& c;
    float s, fontScale;

    ImVec2 at(float x,float y) const {return {layout.screen.x+x*s,layout.screen.y+y*s};}
    PhoneRect rect(float x,float y,float w,float h) const {
        const auto p=at(x,y);
        return {p.x,p.y,w*s,h*s};
    }
    void box(float x,float y,float w,float h,ImU32 color,float radius=0) const {
        fill(dl,rect(x,y,w,h),color,radius*s);
    }
    void dot(float x,float y,float radius,ImU32 color) const {
        dl->AddCircleFilled(at(x,y),radius*s,color);
    }
    // 图集按两倍像素导出，UV 以原始 1024×640 画布计算，零点在左上。
    void sprite(PhoneRect uv,PhoneRect dst,ImU32 tint=IM_COL32_WHITE) const {
        if(!state.art.valid())return;
        dl->AddImage(static_cast<ImTextureID>(state.art.id()),at(dst.x,dst.y),at(dst.x+dst.w,dst.y+dst.h),
                     {uv.x/1024,uv.y/640},{(uv.x+uv.w)/1024,(uv.y+uv.h)/640},tint);
    }
    void label(float x,float y,float w,float size,ImU32 color,const std::string& str,
               float align=0,bool bold=true) const {
        if(str.empty())return;
        ImFont* font=ImGui::GetFont();
        // 当前中文字体的字面小于标称行高，给 720p 的次级信息保留清晰字面。
        float px=std::max(13.f,size*s*fontScale*1.14f);
        const float width=font->CalcTextSizeA(px,1e6f,0,str.c_str()).x;
        const float fit=std::min(1.f,w*s/std::max(width,1.f));
        ImVec2 p=at(x,y);
        p.x+=align*(w*s-width*fit);
        p.y+=(size*s-px*fit)*.5f;
        dl->AddText(font,px*fit,p,color,str.c_str());
        if(bold){
            p.x+=std::max(1.f,std::floor(size*s*.046f));
            dl->AddText(font,px*fit,p,color,str.c_str());
        }
    }
    bool button(const char* id,float x,float y,float w,float h) const {
        ImGui::SetCursorScreenPos(at(x,y));
        const bool clicked=ImGui::InvisibleButton(id,{w*s,h*s});
        if(ImGui::IsItemHovered()){
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            box(x,y,w,h,IM_COL32(141,76,0,ImGui::IsItemActive()?48:19),10);
        }
        return clicked;
    }
    void row(float y,const std::string& key,const std::string& value,ImU32 col) const {
        label(328,y,79,14,c.muted,key,0,false);
        label(408,y,130,15,col,value,1);
    }
    void drawMap(const PhoneData& d) const;
    void drawGuide(const PhoneData& d,float lift) const;
    void drawTicket(const PhoneData& d,PhoneMotion motion) const;
    void drawHero(const PhoneData& d,PhoneMotion motion) const;
    void drawSticker(const PhoneData& d,PhoneMotion motion) const;
    void drawSheet(const PhoneData& d) const;
};

void PhonePainter::drawMap(const PhoneData& d) const {
    const auto& t=core::Tuning::instance();
    const auto r=layout.map;
    const double maxSpan=t.f("phone.map_span");
    const double span=std::clamp(d.remainingM*1.4,std::min(maxSpan,t.f("phone.map_min_span")),maxSpan);
    // 短路线向终点偏移，给旗标留白。远处仍以玩家为中心，边界箭头保持方位。
    const double bias=std::clamp((.5-glm::length(d.destination-d.player)/span)*6.,0.,.5);
    const glm::dvec2 center=glm::mix(d.player,d.destination,bias);
    auto pos=[&](glm::dvec2 p){return phoneMapPoint(p,center,span,r);};
    dl->PushClipRect(at(0,0),at(300,300),true);
    box(0,0,300,300,c.block);
    std::vector<ImVec2> points;
    auto polygon=[&](const std::vector<glm::dvec2>& poly,ImU32 color,bool building=false){
        if(poly.size()<3 || !intersects(ride::boundsOf(poly),center,span))return;
        points.clear();
        for(auto it=poly.rbegin();it!=poly.rend();++it)points.push_back(point(pos(*it)));
        const int n=static_cast<int>(points.size());
        if(building){
            for(auto& p:points){p.x+=1.6f*s;p.y+=3*s;}
            dl->AddConvexPolyFilled(points.data(),n,IM_COL32(211,187,149,255));
            for(auto& p:points){p.x-=1.6f*s;p.y-=3*s;}
        }
        dl->AddConvexPolyFilled(points.data(),n,color);
        if(building)dl->AddPolyline(points.data(),n,IM_COL32(255,244,210,170),1.f,ImDrawFlags_Closed);
    };
    if(d.city){
        for(const auto& a:d.city->areas)if(a.kind==ride::CityArea::Kind::Sidewalk)polygon(a.poly,c.background);
        for(const auto& a:d.city->areas)if(a.kind==ride::CityArea::Kind::Junction ||
            a.kind==ride::CityArea::Kind::RoadSegment)polygon(a.poly,c.road);
        // 空地与城市边界外都不能暗示有可通行道路。斜线表示地图外，浅绿表示空地。
        const auto lo=pos(d.city->mapMin),hi=pos(d.city->mapMax);
        auto hatch=[&](ImVec2 a,ImVec2 b){
            if(a.x>=b.x||a.y>=b.y)return;
            dl->PushClipRect(a,b,true);
            for(int i=-300;i<300;i+=13)
                dl->AddLine(at(float(i),300),at(float(i+300),0),IM_COL32(201,170,116,48),s);
            dl->PopClipRect();
        };
        hatch(at(0,0),{float(lo.x),r.y+r.h});
        hatch({float(hi.x),r.y},at(300,300));
        hatch({float(lo.x),r.y},{float(hi.x),float(lo.y)});
        hatch({float(lo.x),float(hi.y)},{float(hi.x),r.y+r.h});
        for(const auto& a:d.city->areas)if(a.kind==ride::CityArea::Kind::LotEmpty)
            polygon(a.poly,IM_COL32(213,222,172,255));
        for(const auto& v:d.city->volumes)polygon(v.footprint,c.building,true);
        for(int i=0;i<ride::kLines;++i){
            const auto p=pos({d.city->lineX[i],d.city->lineZ[i]});
            const float x=static_cast<float>(p.x-r.x)/s,y=static_cast<float>(p.y-r.y)/s;
            if(x>64 && x<272 && d.phase!=2){
                const float offset=x>219?-43.f:7.f;
                label(x+offset,68,36,12,c.muted,phoneStreetName(i,true),.5f,false);
            }
            if(y>60&&y<246)label(32,y-6,44,12,c.muted,phoneStreetName(i,false),.5f,false);
        }
    }
    if(d.route && d.route->size()>1){
        points.clear();
        for(auto p:*d.route)points.push_back(point(pos(p)));
        const int n=static_cast<int>(points.size());
        dl->AddPolyline(points.data(),n,c.surface,15*s);
        dl->AddPolyline(points.data(),n,c.warning,11*s);
        dl->AddPolyline(points.data(),n,c.route,8*s);
    }
    dot(34,34,18,c.surface);
    dl->AddTriangleFilled(at(34,20),at(40,35),at(28,35),c.danger);
    label(25,35,18,11,c.ink,"N",.5f);
    const double scaleM=span>=250?50:span>=120?20:span>=65?10:5;
    const float bar=static_cast<float>(scaleM/span)*300;
    box(21,254,bar+24,30,c.surface,9);
    label(21,256,bar+24,12,c.ink,formatted("%.0f m",scaleM),.5f);
    box(33,275,bar,2,c.ink);box(33,271,2,5,c.ink);box(31+bar,271,2,5,c.ink);

    const auto dest=pos(d.destination),edge=phoneMapEdge(dest,r,19*s);
    const auto p=pos(d.player),f=phoneHeading(d.heading);
    const glm::dvec2 right(-f.y,f.x);
    const double k=s;
    if(d.phase==2 && !d.canceled){
        dot(150,177,58,IM_COL32(255,180,20,70));
        dot(150,177,35,c.surface);dot(150,177,31,c.accent);
        dl->AddLine(at(136,177),at(146,187),c.ink,6*s);
        dl->AddLine(at(146,187),at(165,166),c.ink,6*s);
        box(96,87,108,36,c.ink,13);
        label(96,94,108,20,c.surface,"已到达",.5f);
    }else{
        if(glm::length(dest-edge)>1){
            const auto dir=glm::normalize(dest-edge);
            const glm::dvec2 side(-dir.y,dir.x);
            dl->AddCircleFilled(point(edge),15*s,c.ink);
            dl->AddTriangleFilled(point(edge+dir*10.*k),point(edge-dir*6.*k+side*7.*k),point(edge-dir*6.*k-side*7.*k),c.accent);
        }else if(glm::length(dest-p)>24*s){
            const float x=static_cast<float>(dest.x-r.x)/s,y=static_cast<float>(dest.y-r.y)/s;
            const float py=std::max(44.f,y);
            sprite({880,455,48,58},{x-19.2f,py-43.2f,38.4f,46.4f});
            for(int i=0;i<4;++i)for(int j=0;j<3;++j)
                if((i+j)%2==0)box(x-6+3.5f*i,py-32+3.5f*j,3.5f,3.5f,c.surface);
            if(y<44)dot(x,y,4,c.warning);
        }
        dl->AddTriangleFilled(point(p),point(p+f*70.*k-right*38.*k),point(p+f*70.*k+right*38.*k),IM_COL32(255,176,26,65));
        dl->AddCircleFilled(point(p),28*s,IM_COL32(255,176,26,80));
        dl->AddCircleFilled(point(p),22*s,c.surface);
        dl->AddCircleFilled(point(p),19*s,c.ink);
        dl->AddTriangleFilled(point(p+f*13.*k),point(p-f*9.*k+right*10.*k),point(p-f*9.*k-right*10.*k),c.accent);
    }
    dl->PopClipRect();
}

void PhonePainter::drawGuide(const PhoneData& d,float lift) const {
    if(lift>=1)return;
    const bool parking=d.turn==game::Turn::Arrive && d.remainingM<3;
    const bool turn=d.turn==game::Turn::Left || d.turn==game::Turn::Right;
    const int icon=parking?2:d.turn==game::Turn::UTurn?1:d.turn==game::Turn::Left?3:d.turn==game::Turn::Right?4:0;
    const float y=44-74*lift;
    dl->PushClipRect(at(300,37),at(566,119-79*lift),true);
    sprite({636.f+76*icon,356,70,70},{311,y-4,70,70});
    if(parking||icon==1)label(390,y+3,162,26,c.ink,parking?"停车送达":"前方掉头");
    else label(390,y-4,160,42,c.ink,formatted("%.0f m",turn?d.turnM:d.remainingM));
    std::string hint=parking?"在光圈内停稳":turn?(icon==3?"左转":"右转"):icon==1?"掉头":"沿路直行";
    if(turn || icon==1)hint+=formatted(" · 距终点 %.0f m",d.remainingM);
    label(390,y+41,161,16,c.ink,hint);
    dl->PopClipRect();
}

static std::string resultName(const PhoneData& d){
    return d.canceled?"订单取消":d.score.rejected?"顾客拒收":d.result.late()?"超时送达":"准时送达";
}

void PhonePainter::drawHero(const PhoneData& d,PhoneMotion m) const {
    if(m.reveal<=0)return;
    dl->PushClipRect(at(300*(1-m.reveal),0),at(300,300),true);
    sprite({620,8,300,300},{0,0,300,300});
    const bool done=d.phase==2 && d.settlePhase>=2;
    if(done && d.finished && m.score>=1){
        label(24,19,252,17,c.ink,"本局汇总  /  "+std::string(game::titleName(d.totals.title)),.5f);
        label(20,49,260,36,c.ink,formatted("¥ %.2f",d.income),.5f);
        label(25,94,250,14,c.ink,formatted("平均 %.1f 星",d.totals.avgStars)+formatted("   罚款 ¥%.1f",d.totalFines),.5f);
        box(26,124,248,141,c.surface,16);
        for(int i=0;i<3;++i){
            const float y=139.f+i*45.f;
            label(37,y,88,14,c.ink,d.meals[i]);
            label(127,y,83,13,c.muted,formatted("%.0f%%",d.integrity[i]*100)+"  "+std::to_string(d.totals.orders[i].stars)+"星");
            label(209,y,54,14,c.warning,formatted("¥%.1f",d.orderIncome[i]),1);
        }
    }else{
        const std::string caption=done?formatted("完好度 %.0f%%",d.result.integrity*100)+formatted("   ·   用时 %.1f 秒",d.result.timeS):
            formatted("ORDER  /  %02.0f",d.order);
        label(20,17,260,14,c.ink,caption,.5f);
        const auto name=done?resultName(d):d.phase==0?"准备出发":d.canceled?"订单取消":"开箱检查";
        label(20,done?242.f:251.f,260,29,c.ink,name,.5f);
        if(done){
            for(int i=0;i<5;++i){
                const float k=std::clamp(3*m.score-.38f*i,0.f,1.f);
                const float a=26*k;
                if(a>0)sprite({650,450,32,32},{150+(i-2)*30-a/2,215+std::abs(i-2)*2-a/2,a,a},
                    i<d.score.stars?IM_COL32_WHITE:IM_COL32(75,58,34,100));
            }
            if(!d.canceled&&!d.score.rejected&&m.score>.6f){
                for(int i=0;i<8;++i){
                    const float x=i%2?245.f+i*3:56.f-i*4,y=48.f+21*i;
                    dl->AddLine(at(x,y),at(x+(i%3?5:-5),y+9),i%3?c.surface:c.warning,4*s);
                }
            }
        }
    }
    dl->PopClipRect();
}

void PhonePainter::drawTicket(const PhoneData& d,PhoneMotion m) const {
    const bool card=d.phase==0,done=d.phase==2 && d.settlePhase>=2;
    const float y=121-79*m.lift,h=108+75*m.lift;
    const float shift=120*(1-m.enter),x=313+shift;
    dl->PushClipRect(at(300,36),at(566,300),true);
    box(x,y+3,240,h,IM_COL32(210,179,121,66),16);
    box(x,y,240,h,c.surface,16);
    outline(dl,rect(x,y,240,h),c.line,16*s);
    for(int i=0;i<28;++i)box(x+10+8*i,y+64,4,1.4f,c.line);
    for(float dx:{0.f,240.f})dot(x+dx,y+65,5,c.background);
    const std::string status=done?resultName(d):
        d.phase==2?(d.canceled?"已取消":d.opening<.58f?"已到达":"核对中"):
        card?"待出发":d.leftS<0?"已超时":"配送中";
    label(x+13,y+9,52,14,c.ink,formatted("%02.0f",d.order)+(d.run?" / 03":""));
    box(x+70,y+8,done?72.f:52.f,19,IM_COL32(255,236,196,255),5);
    label(x+70,y+10,done?72.f:52.f,13,c.warning,status,.5f);
    label(x+13,y+31,139,21,c.ink,d.food);
    if(m.lift<.5f){
        sprite({700,450,32,32},{x+11,y+76,17,17});
        std::string dest=d.destinationLabel;
        if(dest.ends_with("送达点"))dest.resize(dest.size()-std::string("送达点").size());
        label(x+32,y+77,102,15,c.ink,dest);
        sprite({750,450,32,32},{x+139,y+75,18,18});
        label(x+159,y+73,70,22,d.leftS<0?c.danger:c.warning,duration(d.leftS),1);
    }else if(!done){
        const float p=card?static_cast<float>(1-d.cardS/std::max(.001,d.cardDuration)):d.opening;
        if(m.enter>.95f && m.lift>.8f){
            row(y+73,"送达点",d.destinationLabel,c.ink);
            row(y+100,card?"配送距离":"本单用时",card?formatted("%.0f m",d.routeM):formatted("%.1f 秒",d.result.timeS),c.ink);
            row(y+127,card?"配送时限":"餐品检查",card?duration(d.limitS):d.opening<.58f?"等待开箱":"正在开箱",c.ink);
        }
        box(x+14,y+h-23,212,6,c.line,3);
        box(x+14,y+h-23,212*std::clamp(p,0.f,1.f),6,c.route,3);
    }else{
        label(x+13,y+71,104,13,c.muted,"本单收入");
        label(x+13,y+88,143,33,c.warning,formatted("¥%.2f",d.score.income));
        box(x+165,y+83,62,30,c.block,15);
        label(x+165,y+90,62,14,c.ink,"明细 >",.5f);
        if(button("detail",x+159,y+76,75,44))state.page=PhonePage::Detail;
        if(m.score>.36f){
            // 先按中文字符边界分行，再对每行限宽，长评语也保留全文。
            const auto str="“"+d.review+"”";
            std::vector<size_t> chars;
            for(size_t i=0;i<str.size();++i)
                if((static_cast<unsigned char>(str[i])&0xc0)!=0x80)chars.push_back(i);
            size_t split=chars.size()<=14?str.size():chars[chars.size()/2];
            for(size_t i=5;i<chars.size() && i<15;++i)
                if(str.compare(chars[i],3,"，")==0 && chars.size()-i<16){split=chars[i+1];break;}
            label(x+13,y+128,214,15,c.ink,str.substr(0,split));
            label(x+13,y+150,214,15,c.ink,str.substr(split));
        }
    }
    dl->PopClipRect();
    if(m.lift<.5f){
        sprite({10,550,236,46},{315,245,236,46});
        if(!state.notices.history().empty())dot(477,251,3,c.warning);
        if(d.phase==1)for(int i=1;i<4;++i){
            ImGui::PushID(i);
            if(button("tab",310+i*61.5f,239,61.5f,49))state.page=static_cast<PhonePage>(i);
            ImGui::PopID();
        }
    }else if(done){
        box(313,239,74,43,c.line,14);
        sprite({800,450,32,32},{324,252,17,17});
        label(345,252,34,15,c.ink,"重来");
        sprite({290,555,240,43},{394,239,159,43});
        label(403,250,91,17,c.ink,d.finished?"再来一局":"下一单",.5f);
        outline(dl,rect(495,250,45,21),c.warning,5*s);
        label(495,253,45,13,c.ink,"Enter",.5f);
        if(button("restart",313,239,74,43))state.pending=core::keyBit(core::Key::Restart);
        if(button("next",394,239,159,43))state.pending=core::keyBit(core::Key::NextOrder);
    }else{
        sprite({290,555,240,43},{313,239,240,43});
        if(card){
            label(313,250,240,17,c.ink,formatted("%.0f 秒后出发",std::ceil(d.cardS)),.5f);
        }else{
            label(350,250,122,17,c.ink,"查看结算",.5f);
            outline(dl,rect(465,250,36,21),c.warning,5*s);
            label(465,253,36,13,c.ink,"Tab",.5f);
            if(button("skip",313,239,240,43))state.pending=core::keyBit(core::Key::LookBox);
        }
    }
}

// 明细抽屉只替换右侧信息，左侧仍保留对应的餐品。
void PhonePainter::drawSticker(const PhoneData& d,PhoneMotion m) const {
    if(d.finished && m.score>=1)return;
    if(d.run){
        const float shift=120*(1-m.enter);
        const float u=m.reveal;
        const float scale=.39f+.61f*u;
        const float cx=501-351*u+shift;
        const float cy=154-79*m.lift+55*u-22*std::sin(3.14159265f*u);
        sprite({210.f*(d.order-1),350,208,184},{cx-104*scale,cy-93*scale,208*scale,184*scale});
    }else if(m.reveal>=1){
        // 旧单局的汤和薯条与三单餐品不同，使用原餐品名。
        label(26,117,248,30,c.ink,d.food,.5f);
    }
}

void PhonePainter::drawSheet(const PhoneData& d) const {
    const auto page=state.page;
    const char* title=page==PhonePage::Order?"配送订单":page==PhonePage::Messages?"配送消息":
                      page==PhonePage::Income?"本局收入":"本单明细";
    box(300,0,266,300,c.background);
    label(311,14,28,22,c.ink,"<",.5f);
    label(348,14,177,20,c.ink,title);
    box(314,51,238,219,c.surface,16);
    if(page==PhonePage::Order){
        row(67,"餐品",d.food,c.ink);
        row(106,"送达点",d.destinationLabel,c.ink);
        row(145,"剩余路程",formatted("%.0f m",d.remainingM),c.ink);
        row(184,"配送时限",duration(d.limitS),c.ink);
        row(223,d.leftS<0?"已超时":"剩余时间",duration(d.leftS),c.warning);
    }else if(page==PhonePage::Messages){
        float y=64;
        if(state.notices.history().empty())label(330,y,204,15,c.muted,"暂无配送提醒");
        for(auto it=state.notices.history().rbegin();it!=state.notices.history().rend() && y<230;++it){
            label(327,y,210,14,c.ink,it->text);
            label(327,y+21,210,12,c.muted,"配送提醒  "+duration(it->born),0,false);
            y+=51;
        }
    }else if(page==PhonePage::Income){
        for(int i=0;i<d.completed;++i)row(69+i*34.f,d.meals[i],formatted("¥ %.2f",d.orderIncome[i]),c.ink);
        if(d.completed==0)row(69,"已完成","0 单",c.ink);
        row(151,"本单罚款",formatted("¥ %.2f",d.fineYuan),c.danger);
        row(188,"已结罚款",formatted("¥ %.2f",d.totalFines),c.muted);
        row(225,"已结收入",formatted("¥ %.2f",d.income),c.warning);
    }else{
        row(63,"用时 / 时限",formatted("%.1f",d.result.timeS)+formatted(" / %.1f 秒",d.result.limitS),c.ink);
        row(92,"完好度",formatted("%.0f%%",d.result.integrity*100),c.ink);
        if(d.canceled || d.score.rejected){
            row(129,resultName(d),"配送费不计入",c.danger);
        }else{
            row(121,"配送费",formatted("¥ %.2f",d.baseFee),c.ink);
            row(150,d.score.integrityDelta<0?"餐损":"小费",formatted("%+.2f",d.score.integrityDelta),c.ink);
            row(179,d.result.late()?"超时扣款":"提前奖励",formatted("%+.2f",d.score.timeDelta),c.ink);
        }
        row(208,"本单收入",formatted("¥ %.2f",d.score.income),c.warning);
        row(237,"另扣罚款",formatted("¥ %.2f",d.fineYuan),c.muted);
    }
    if(button("back",303,3,80,44))state.page=PhonePage::Navigation;
}

}  // namespace
PhoneLayout phoneLayout(float x,float y,float width,float height,float inset) {
    PhoneLayout l; if(width<=0 || height<=0){l.compact=true;return l;}
    // 使用同一个缩放倍数，剩余空间平分到机身两边，避免中间帧压扁地图。
    const float pad = std::clamp(inset,0.f,24.f)*std::min(width/610.f,height/344.f);
    const float s = l.scale = std::min((width-2*pad)/598.f,(height-2*pad)/332.f);
    l.device={x+(width-598*s)*.5f,y+(height-332*s)*.5f,598*s,332*s};
    l.screen=insetRect(l.device,16*s);
    l.body=l.screen;
    l.map={l.screen.x,l.screen.y,300*s,300*s};
    const float side=l.map.x+l.map.w;
    l.status={side,l.screen.y,266*s,36*s};
    l.info={side,l.screen.y+36*s,265*s,198*s};
    l.tabs={side+10*s,l.screen.y+239*s,246*s,49*s};
    l.compact=width<280 || height<150 || s<=0;
    return l;
}
glm::dvec2 phoneMapPoint(glm::dvec2 world,glm::dvec2 center,double span,const PhoneRect& map) {
    const double pixels=map.w/std::max(span,1e-6);
    return glm::dvec2(map.x+map.w*.5,map.y+map.h*.5)+(world-center)*pixels;
}
glm::dvec2 phoneMapEdge(glm::dvec2 p,const PhoneRect& map,double inset) {
    const glm::dvec2 center(map.x+map.w*.5,map.y+map.h*.5),v=p-center;
    const double hx=std::max(0.0,map.w*.5-inset),hy=std::max(0.0,map.h*.5-inset);
    double k=1;
    if(std::abs(v.x)>1e-12)k=std::min(k,hx/std::abs(v.x));
    if(std::abs(v.y)>1e-12)k=std::min(k,hy/std::abs(v.y));
    return center+v*k;
}
glm::dvec2 phoneHeading(double heading){return {-std::sin(heading),-std::cos(heading)};}
std::string phoneStreetName(int index,bool vertical) {
    const char* names[]={"一","二","三","四","五","六","七"};
    return std::string(names[std::clamp(index,0,6)])+(vertical?"街":"路");
}
std::string phoneDestinationLabel(const ride::CityLayout& city,glm::dvec2 destination) {
    double distance=1e30;bool vertical=true;int index=0;double signedOffset=0;
    for(int i=0;i<ride::kLines;++i){
        const double dx=destination.x-city.lineX[static_cast<size_t>(i)],dz=destination.y-city.lineZ[static_cast<size_t>(i)];
        if(std::abs(dx)<distance){distance=std::abs(dx);vertical=true;index=i;signedOffset=dx;}
        if(std::abs(dz)<distance){distance=std::abs(dz);vertical=false;index=i;signedOffset=dz;}
    }
    return phoneStreetName(index,vertical)+" · "+(vertical?(signedOffset>=0?"东侧送达点":"西侧送达点"):(signedOffset>=0?"南侧送达点":"北侧送达点"));
}
void PhoneNotices::expire(double now) {
    std::erase_if(m_visible,[&](const PhoneNotice& n){return n.expires<=now;});
}
void PhoneNotices::clear(){m_visible.clear();m_history.clear();}
void PhoneNotices::push(PhoneEvent event,std::string value,double now,double durationS) {
    expire(now); if(durationS<=0)return;
    for(auto& n:m_visible)if(n.event==event){
        n.text=value;
        for(auto it=m_history.rbegin();it!=m_history.rend();++it)if(it->event==event&&it->born==n.born){it->text=value;break;}
        return;
    }
    PhoneNotice n{event,std::move(value),now,now+durationS};
    if(m_visible.size()==2)m_visible.pop_front(); m_visible.push_back(n);
    if(m_history.size()==12)m_history.pop_front();m_history.push_back(std::move(n));
}
core::KeyBits PhoneState::takeKeys() { return std::exchange(pending,0); }
void PhoneState::reset() {
    page=PhonePage::Navigation;
    pending=0;
    notices.clear();
    m_previous={};
}
PhoneMotion phoneMotion(const PhoneData& d) {
    const auto ease=[](double u){
        const float k=static_cast<float>(std::clamp(u,0.0,1.0));
        return k*k*(3-2*k);
    };
    if(d.phase==0) {
        // 倒计时最后一小段把贴纸送回票根，开箱的倒放只控制 3D 机位。
        const double span=std::min(.55,d.cardDuration*.5);
        const float u=span>0 ? ease(d.cardS/span) : 0;
        return {u,u,0,ease((d.cardDuration-d.cardS)/.32)};
    }
    if(d.phase!=2)return {};
    if(d.settlePhase==1)
        return {ease(d.opening/.28),ease((d.opening-.58)/.42),0,1};
    const float result=d.settlePhase==3 || d.lineDelay<=0 ? 1.f : ease(d.settleElapsed/(4*d.lineDelay));
    return {1,1,result,1};
}
void PhoneState::observe(const PhoneObservation& x,double now,double durationS) {
    notices.expire(now);
    const auto emit=[&](PhoneEvent event,const char* text){notices.push(event,text,now,durationS);};
    if(x.crash&&!m_previous.crash)emit(PhoneEvent::Crash,"发生碰撞 · 稍候恢复起步");
    if(x.walking&&!m_previous.walking)emit(PhoneEvent::Walking,"推车中 · S 后退 / A D 转向 / W 上车");
    if(x.foot&&!m_previous.foot)emit(PhoneEvent::Foot,"正在撑地 · 请减小转向");
    if(x.police&&!m_previous.police)emit(PhoneEvent::Police,"前方路口有交警 · 注意信号灯");
    if(x.fines>m_previous.fines)notices.push(PhoneEvent::Fine,"闯红灯罚款 "+formatted("¥ %.0f",x.fineYuan),now,durationS);
    if(x.late&&!m_previous.late)emit(PhoneEvent::Late,"已超时 · 请尽快安全送达");
    if(x.phase==2&&m_previous.phase!=2)emit(x.canceled?PhoneEvent::Canceled:PhoneEvent::Delivered,x.canceled?"订单已取消":"本单已送达");
    m_previous=x;
}
void registerPhoneTuning() {
    auto& t=core::Tuning::instance();
    t.def("phone.inset",6,0,24,"手机机身距右上格的边距（基准 1600×900 像素）");
    t.def("phone.font_scale",1,0.8,1.3,"手机文字倍率；整体跟随窗口，主信息保留最小字号");
    t.def("phone.map_span",240,60,800,"局部地图最大显示边长 m；北向上、跟随玩家");
    t.def("phone.map_min_span",90,30,300,"接近终点时地图最小显示边长 m，不超过最大边长");
    t.def("phone.notice_s",3.8,1,10,"手机通知持续的物理时间 s，最多同时两条");
    t.defColor("phone.shell",{.20,.18,.16},"手机深褐石墨外壳（sRGB）");
    t.defColor("phone.background",{1,0.98,0.94},"手机暖米白背景（sRGB）");
    t.defColor("phone.surface",{1,0.996,0.98},"手机象牙白卡片底色（sRGB）");
    t.defColor("phone.ink",{0.16,0.14,0.13},"手机深褐主文字（sRGB）");
    t.defColor("phone.muted",{0.47,0.43,0.38},"手机暖灰次要文字（sRGB）");
    t.defColor("phone.line",{0.91,0.86,0.77},"手机浅砂色细分隔线（sRGB）");
    t.defColor("phone.accent",{1,0.72,0.16},"OneMile 芒果黄强调色（sRGB）");
    t.defColor("phone.route",{1,0.64,0.12},"手机琥珀色导航路线（sRGB）");
    t.defColor("phone.block",{0.96,0.91,0.83},"地图浅砂色街区底色（sRGB）");
    t.defColor("phone.building",{0.91,0.84,0.71},"地图暖灰建筑轮廓填色（sRGB）");
    t.defColor("phone.road",{1,0.99,0.96},"地图米白道路底色（sRGB）");
    t.defColor("phone.warning",{0.78,0.29,0.05},"手机暖橙警告与目的地颜色（sRGB）");
    t.defColor("phone.danger",{.67,.27,.21},"手机超时与罚款砖红色（sRGB）");
}

void drawPhone(const PhoneData& d,PhoneState& state,const PhoneRect& bounds) {
    auto* dl=ImGui::GetWindowDrawList();
    const auto& t=core::Tuning::instance();
    const auto l=phoneLayout(bounds.x,bounds.y,bounds.w,bounds.h,static_cast<float>(t.f("phone.inset")));
    const Colors c;
    fill(dl,bounds,c.shell);
    if(l.compact){
        dl->AddText(point(bounds.x+6,bounds.y+8),c.surface,"请扩大窗口以查看手机");
        return;
    }
    if(!state.triedArt){
        state.triedArt=true;
        // ImGui 直接写显示颜色，图集不用 PBR 的 sRGB 解码，也不翻转行。
        if(!state.art.create(gfx::loadImage(core::projectPath("assets/onemile.png"),4,false),false))
            std::fprintf(stderr,"[WARN] OneMile 图集缺失，使用文字界面\n");
    }
    const PhonePainter p{dl,l,state,c,l.scale,static_cast<float>(t.f("phone.font_scale"))};
    const auto m=phoneMotion(d);
    p.box(0,0,566,300,c.background);
    if(m.reveal<1)p.drawMap(d);
    p.drawHero(d,m);
    p.sprite({620,315,232,24},{315,10,232,24});
    if(!state.art.valid())p.label(315,12,116,18,c.ink,"OneMile");
    const int minutes=720+static_cast<int>(d.now/60);
    char clock[16];
    std::snprintf(clock,sizeof(clock),"%02d:%02d",(minutes/60)%24,minutes%60);
    p.label(458,15,42,13,c.ink,clock,1);
    if(state.page!=PhonePage::Navigation)p.drawSheet(d);
    else{
        p.drawGuide(d,m.lift);
        p.drawTicket(d,m);
    }
    if(state.page==PhonePage::Navigation || state.page==PhonePage::Detail)p.drawSticker(d,m);
    if(d.phase==1){
        float y=9;
        for(const auto& n:state.notices.visible()){
            const float top=y-8*static_cast<float>(std::clamp(1-(d.now-n.born)/.18,0.,1.));
            p.box(21,top,258,33,c.surface,11);
            p.box(30,top+10,4,13,c.warning,2);
            p.label(40,top+9,228,14,c.ink,n.text);
            y+=38;
        }
        std::string hint;
        if(d.crash)hint="碰撞后等待起步";
        else if(d.walking)hint="推车中 · W 上车";
        else if(d.foot)hint="正在撑地";
        else if(d.policeM>=0 && d.policeM<=t.f("police.warn_m"))hint=formatted("前方 %.0f m 有交警",d.policeM);
        if(!hint.empty()){
            p.box(115,254,164,28,c.ink,12);
            p.label(120,260,154,14,c.surface,hint,.5f);
        }
    }
    p.sprite({0,0,610,344},{-22,-22,610,344});
    p.dot(13,150,6.3f,IM_COL32(6,6,9,255));
    p.dot(14,148,1.5f,IM_COL32(74,74,89,255));
    p.box(237,292,92,3,IM_COL32(30,24,18,160),2);
}
}  // namespace ui
