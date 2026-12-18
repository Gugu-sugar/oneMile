#include "game/scenes/street_shop.h"
#include "game/scenes/city.h"
#include <fstream>
#include <iterator>

#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>

namespace game {
// 单通道遮罩，按「巷口面馆 / 取餐窗口」两行排，行 0 对应纹理 v=0。
// GPU 仅保存所需字形，字库沿用 app.cpp 的本机候选，不依赖 UI 图集生命周期。
gfx::Image shopLetters() {
    constexpr int kCell = 128;
    constexpr char32_t kText[] = U"巷口面馆取餐窗口";
    for (const char* path : {"C:/Windows/Fonts/msyh.ttc","C:/Windows/Fonts/NotoSansSC-VF.ttf","C:/Windows/Fonts/simhei.ttf"}) {
        std::ifstream stream(path,std::ios::binary);
        if (!stream) continue;
        std::vector<unsigned char> bytes(std::istreambuf_iterator<char>(stream), {});
        if (bytes.size()<16) continue;
        const int offset=stbtt_GetFontOffsetForIndex(bytes.data(),0);
        stbtt_fontinfo info{};
        if (offset<0 || !stbtt_InitFont(&info,bytes.data(),offset)) continue;
        gfx::Image image{4*kCell,2*kCell,1,{}};
        image.data.resize(image.width*image.height);
        const float scale=stbtt_ScaleForPixelHeight(&info,128.f);
        bool good=true;
        for (int i=0;i<8;++i) {
            int x0,y0,x1,y1;
            const int glyph=stbtt_FindGlyphIndex(&info,int(kText[i]));
            stbtt_GetGlyphBitmapBox(&info,glyph,scale,scale,&x0,&y0,&x1,&y1);
            int w=x1-x0,h=y1-y0;
            if (!glyph || w<=0 || h<=0 || w>kCell-4 || h>kCell-4) { good=false; break; }
            const int x=i%4*kCell+(kCell-w)/2,y=i/4*kCell+(kCell-h)/2;
            stbtt_MakeGlyphBitmap(&info,image.data.data()+y*image.width+x,w,h,image.width,scale,scale,glyph);
        }
        if (good) {
            std::fprintf(stderr,"[INFO] T029a 招牌字形 %s\n",path);
            return image;
        }
    }
    std::fprintf(stderr,"[WARN] T029a 缺少中文字体，改用碗筷图案\n");
    return {};
}

// 局部 x 向东、y 向上，d 为向街道伸出的距离。所有门面组件共用同一原点。
// 固定的门窗尺寸为模型比例（米），可调整的店铺参数由 street.* 提供。
void CityScene::buildShop() {
    const float w=m_shop.width(), depth=m_shop.depth;
    const float origin=(m_shop.left+m_shop.right)*.5f;
    const glm::vec3 ivory(.94f,.84f,.66f), plaster(.84f,.78f,.68f), oak(.56f,.29f,.13f);
    const glm::vec3 brass(.93f,.62f,.25f), ink(.15f,.12f,.11f), glass(.15f,.29f,.37f);
    const glm::vec3 orange(.98f,.36f,.065f), warm(1.f,.77f,.39f), terra(.66f,.16f,.06f);
    float shift=0;
    auto box=[&](float x,float y,float d,float width,float h,float thick,glm::vec3 color, ShopPart part=ShopSolid) {
        m_shopParts[part].add({origin+x+shift,y,m_shop.z-d},{width,h,thick},color);
    };
    // 背墙和内衬封闭原面片的开口，碰撞仍由原楼体负责。
    const float half=m_shop.halfShop();
    // 原楼侧墙仍在 ±w/2。内衬必须收在里面，避免转角橱窗与内衬争抢深度。
    const float lining=w-.12f;
    box(0,2,-depth,lining,4,.10f,oak);
    box(0,.16f,-depth*.5f,lining,.04f,depth,plaster);
    box(0,3.92f,-depth*.5f,lining,.16f,depth,ink);
    for(float sign : {-1.f,1.f}) {
        shift=0;
        box(sign*(w*.5f-.10f),2,-depth*.5f,.12f,4,depth,plaster);
        shift=m_shop.shift();
        box(sign*half,2,-depth*.5f,.26f,4,depth+.32f,ivory);
        // 两侧用竖向墙柱隔开暖色店铺，避免延续整排的店标。
        float run=w*.5f-half-sign*shift;
        float mid=sign*(half+run*.5f);
        // 正面层覆盖顶板和侧板前沿，后缘止于原墙外 1 cm。
        box(mid,2,.04f,run,4,.06f,plaster);
        box(mid,.38f,.08f,run-.02f,.44f,.08f,ink);
        if(sign>0) {
            // 相邻住宅门、门楣、分格玻璃和拉手
            box(mid,1.63f,.09f,2.38f,2.96f,.23f,ink);
            for(float j : {-1.f,1.f}) {
                box(mid+j*.55f,1.8f,.22f,1.01f,2.27f,.04f,glass,ShopGlass);
                box(mid+j*.10f,1.32f,.27f,.04f,.61f,.06f,brass);
            }
            box(mid,3.16f,.36f,2.75f,.14f,.86f,ink);
            // 搪瓷 18 号牌挂在门侧，朝 -Z 看时画面向右对应 -X。
            const float plate=mid-1.327f;
            box(plate,1.76f,.105f,.26f,.38f,.06f,brass);
            box(plate,1.76f,.141f,.236f,.35f,.024f,glass);
            box(plate+.068f,1.76f,.163f,.019f,.16f,.018f,ivory);
            for(float y:{1.68f,1.76f,1.84f}) box(plate-.033f,y,.163f,.095f,.019f,.018f,ivory);
            for(float x:{plate+.005f,plate-.071f}) box(x,1.76f,.161f,.019f,.16f,.016f,ivory);
        } else {
            box(mid,1.55f,.10f,run*.80f,2.77f,.09f,ink);
            box(mid,1.514f,.16f,run*.76f,2.622f,.056f,{.46f,.49f,.48f},ShopShutter);
        }
    }
    // 一扇玻璃门，余下是敞开的取餐窗。柜台和后墙相距真实深度。
    // 东侧入口，取餐窗在西侧，菜单按正面从右向左排列世界 X。
    const float door=half-1.15f;
    box(door,1.47f,-.26f,1.91f,2.68f,.09f,ink);
    box(door,1.61f,-.203f,1.65f,2.12f,.04f,glass,ShopGlass);
    box(door-.57f,1.35f,-.14f,.06f,.67f,.08f,brass);
    box(-1, .59f,-.18f,2*half-2,.85f,.40f,oak);
    for(float x=-half+.22f;x<half-2.1f;x+=.18f)
        box(x,.59f,.04f,.064f,.81f,.05f,terra);
    box(-1,1.04f,-.12f,2*half-2,.12f,.68f,ivory);
    // 出餐托盘紧贴台面，封口折边、订单小票和贴纸各自有厚度。
    const float pickup=-half+1.24f;
    box(pickup,1.126f,-.036f,1.56f,.052f,.49f,ink);
    box(pickup,1.15f,.196f,1.58f,.07f,.036f,brass);
    for(int i=0;i<3;++i) {
        const float x=pickup+.465f*(i-1),h=.45f+.085f*(i==1)-.064f*(i==2);
        const float d=-.061f+i*.031f;
        const glm::vec3 paper=i==1 ? ivory : glm::vec3(.83f,.60f,.33f);
        box(x,1.152f+.5f*h,d,.39f,h,.265f,paper);
        box(x,1.152f+h,d,.408f,.075f,.273f,paper*.89f);
        box(x,1.152f+h-.055f,d+.148f,.092f,.19f,.027f,terra);
        box(x-.086f,1.152f+h*.44f,d+.144f,.13f,.17f,.015f,ivory,ShopPoster);
    }
    box(-1,2.37f,-depth+.08f,2*half-2.35f,.61f,.09f,ink);
    box(-1,1.1f,-depth+.31f,2*half-2.34f,.095f,.56f,oak);
    // 取餐牌挂在外沿，保证斜视时也不会被立柱挡住。
    box(-1,2.46f,1.41f,1.92f,.51f,.07f,ink);
    box(-1,2.46f,1.46f,1.79f,.43f,.04f,ivory,ShopMenu);
    // 玻璃门上的纸质菜单、分格窗和黄铜踢脚线
    box(door,1.71f,-.155f,.72f,.87f,.025f,ivory,ShopPoster);
    box(door,.47f,-.164f,1.76f,.045f,.05f,brass);
    box(door,2.26f,-.162f,1.78f,.058f,.045f,oak);
    for(int i=0;i<5;++i) {
        const float x=-half+.57f+i*(2*half-3.25f)/4.f;
        box(x,2.32f,-depth+.14f,.64f,.47f,.03f,ivory,ShopPoster);
    }
    for(int j=0;j<6;++j) {
        float x=-half+.51f+j*(2*half-3.f)/5.f;
        float h=.28f+.073f*(j%3);
        box(x,1.148f+h*.5f,-depth+.22f,.31f,h,.25f,j%2?ivory:brass);
        box(x,1.148f+h,-depth+.22f,.34f,.056f,.28f,ink);
        box(x,1.28f,-depth+.36f,.15f,.14f,.028f,terra);
    }
    for(float x : {-half+.12f,-1.f,half-2.05f,half-.12f})
        box(x,1.54f,.05f,.12f,2.81f,.19f,ink);
    for(float x : {-half+.82f,.57f,half-1.24f}) {
        box(x,2.63f,.35f,.034f,.65f,.034f,ink);
        box(x,2.39f,.35f,.28f,.13f,.28f,ink);
        box(x,2.32f,.35f,.47f,.075f,.44f,brass);
        box(x,2.19f,.35f,.29f,.21f,.28f,warm,ShopLamp);
    }
    // 陶红条纹斜棚，前沿、支撑与主招各自投影。
    box(0,2.92f,.66f,2*half,.075f,1.42f,terra,ShopAwning);
    m_shopParts[ShopAwning].all.back().model[2].y=.32f;
    m_shopParts[ShopAwning].spheres.back().w+=.32f;
    box(0,2.65f,1.34f,2*half,.24f,.06f,terra,ShopAwning);
    box(0,2.54f,1.35f,2*half,.03f,.07f,ivory);
    for(float j : {-1.f,1.f}) box(j*(half-.17f),2.73f,.68f,.07f,.07f,1.32f,ink);
    box(0,3.54f,.12f,2*half,.96f,.29f,ink);
    box(0,3.54f,.28f,2*half-.15f,.86f,.06f,orange,ShopFront);
    for(float y : {3.13f,3.94f}) box(0,y,.322f,2*half-.12f,.026f,.03f,brass);
    // 挂牌两面分别按观察方向排字，悬在车手头顶以上。
    float sx=half-.18f;
    for(float y : {2.95f,4.06f}) box(sx,y,.64f,.08f,.08f,1.38f,ink);
    float scale=m_signScale;
    box(sx,3.51f,1.38f,.21f,1.94f*scale,.98f*scale,ink);
    box(sx,3.51f,1.38f,.24f,1.80f*scale,.87f*scale,orange,ShopBlade);
    // 二楼有厚度的窗框、挑台、栏杆与一组室外机。
    shift=0;
    float floorH=std::max(2.6f,(m_shop.height-4)/std::max(1.f,std::round((m_shop.height-4)/3.f)));
    float bay=w/std::max(1.f,std::round(w/m_shopBay));
    for(float x=(bay-w)*.5f;x<w*.5f;x+=bay) {
        box(x,5.46f,.044f,.62f*bay,1.78f,.08f,glass,ShopGlass);
        for(float j : {-1.f,0.f,1.f}) box(x+j*bay*.31f,5.46f,.11f,.074f,1.92f,.14f,ivory);
        for(float y : {4.54f,6.38f}) box(x,y,.10f,.65f*bay,.095f,.21f,ivory);
    }
    box(0,4.37f,.44f,half*2,.18f,1.f,plaster);
    box(0,5.29f,.87f,half*2,.06f,.07f,ink);
    for(float x=-half;x<=half;x+=.28f) box(x,4.83f,.87f,.034f,.92f,.04f,ink);
    float ac=half+1.32f;
    box(ac,4.97f,.31f,1.18f,.78f,.49f,ivory,ShopFan);
    for(float j : {-1.f,1.f}) box(ac+.4f*j,4.51f,.33f,.07f,.10f,.68f,ink);
    for(float y=4.f+floorH;y<m_shop.height;y+=floorH)
        box(0,y,.07f,w,.09f,.17f,plaster);
}
} // namespace game
