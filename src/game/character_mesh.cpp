#include "game/character_mesh.h"

#include <glad/gl.h>
#include <algorithm>
#include <span>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <numbers>

namespace game {
namespace {
using V = glm::vec3;
using enum Finish;
constexpr float kTau = 2.f * std::numbers::pi_v<float>;

// 由下到上排列。尺寸均以米计，颜色管这一圈到下一圈。正 z 是背部。
struct Ring {
    float y, rx, rz;
    Finish finish = Base;
    float z = 0, tilt = 0, dip = 0, fullness = 0;
    V at(float a) const {
        const float c = std::cos(a), s = std::sin(a);
        return {rx*s, y + tilt*c - dip*std::abs(c), z + rz*c*(1.f+fullness*s*s)};
    }
};

// 袖笼留在两侧，从正背面各绕过 7 格后才接入袖山，保留肩胛和背板。
constexpr int kBottom = 9, kTop = 16, kAround = 48, kStart = 7, kSide = kAround/2-2*kStart;
constexpr Ring kCoat[] = {
    {-.030f,.157f,.116f,Ink},{.001f,.166f,.125f,Panel},{.019f,.182f,.138f,Base},
    {.061f,.187f,.140f,Base},{.092f,.179f,.126f,Base},{.113f,.185f,.132f,Base},
    {.171f,.170f,.113f,Base},{.225f,.184f,.125f},{.254f,.190f,.133f},
    {.338f,.201f,.133f,Base,0,0,0,.05f},{.373f,.210f,.134f,Base,0,0,0,.12f},
    {.386f,.223f,.135f,Tape,0,0,-.017f,.17f},{.400f,.229f,.135f,Amber,0,0,-.017f,.19f},
    {.454f,.244f,.131f,Panel,0,0,-.017f,.24f},{.507f,.245f,.124f,Panel,0,0,0,.25f},
    {.533f,.229f,.116f,Panel,0,0,0,.23f},{.559f,.186f,.106f,Panel,0,0,0,.13f},
    {.576f,.142f,.096f,Panel},{.586f,.105f,.087f,Panel},{.589f,.072f,.066f}
};

gfx::Vertex sample(const Ring* first, const Ring* last, const Ring* r, int i, int n) {
    auto point = [n](const Ring* row, int j) { return row->at(kTau * float((j+n)%n) / float(n)); };
    const V across = point(r,i+1) - point(r,i-1);
    const V up = point(r == last ? r : r+1,i) - point(r == first ? r : r-1,i);
    return {point(r,i),glm::normalize(glm::cross(across,up))};
}

struct Tailor {
    CharacterPart pieces;

    // 截面环向切线 × 衣长方向切线给出外法线。相邻颜色各存一份边界点，
    // 仍用同一对前后截面求导，色带处的高光因此连续。封口另存顶点，保留硬边。
    void loft(std::span<const Ring> profile, int n) {
        const Ring* first = profile.data();
        const Ring* last = first+profile.size()-1;
        for (const Ring* row = first; row < last; ++row) {
            auto& s = pieces[size_t(row->finish)];
            const auto start = uint32_t(s.vertices.size());
            for (int i = 0; i < n; ++i) {
                for (const Ring* r : {row, row+1}) s.vertices.push_back(sample(first,last,r,i,n));
                const int col = i%(kAround/2);
                if (first == kCoat && row-first >= kBottom && row-first < kTop &&
                    col >= kStart && col < kStart+kSide) continue;
                const auto a = start + 2*i, b = start + 2*((i+1)%n);
                s.indices.insert(s.indices.end(), {a,b,a+1, a+1,b,b+1});
            }
        }
        for (const Ring* r : {first,last}) {
            auto& s = pieces[size_t((r == first ? r : r-1)->finish)];
            const auto center = uint32_t(s.vertices.size());
            const V normal = glm::normalize(V(0,1,-r->tilt/r->rz)) * (r == first ? -1.f : 1.f);
            s.vertices.push_back({V(0,r->y,r->z),normal});
            for (int i = 0; i < n; ++i) {
                s.vertices.push_back({r->at(kTau*float(i)/float(n)),normal});
                auto a = center+1+i, b = center+1+(i+1)%n;
                if (r == first) std::swap(a,b);
                s.indices.insert(s.indices.end(), {center,a,b});
            }
        }
    }

    void loft(std::initializer_list<Ring> profile, int n = 20) {
        loft(std::span<const Ring>(profile),n);
    }

    // 小体块（面部、护垫等），用椭球解析梯度求法线。
    void oval(Finish f, V p, V radii, float pitch = 0, float roll = 0) {
        auto& s = pieces[size_t(f)];
        const auto rot = glm::mat3(glm::rotate(glm::rotate(glm::mat4(1),roll,V(0,0,1)),pitch,V(1,0,0)));
        constexpr int n = 16, rows = 8;
        const auto start = uint32_t(s.vertices.size());
        for (int j = 0; j <= rows; ++j) {
            const float lat = kTau*(float(j)/rows-.5f)*.5f;
            for (int i = 0; i < n; ++i) {
                const float a = kTau*float(i)/n;
                const V v(std::sin(a)*std::cos(lat),std::sin(lat),std::cos(a)*std::cos(lat));
                s.vertices.push_back({p + rot*(v*radii),rot*glm::normalize(v/radii)});
                const auto u = start+j*n+i, b = start+j*n+(i+1)%n;
                if (j && j < rows) s.indices.insert(s.indices.end(), {u,b,u+n});
                if (j < rows-1) s.indices.insert(s.indices.end(), {u+n,b,b+n});
            }
        }
    }

    // 贴着每一层盔壳走一段弧，形成从后脑向盔顶收窄的通风槽。
    // 单独的扁椭球和盔顶曲率不同，视线放低时会露出断口。
    void vent(const Ring* rings, float side) {
        auto& s = pieces[size_t(Ink)];
        const auto start = uint32_t(s.vertices.size());
        constexpr float centers[] = {.51f,.53f,.57f,.66f,.89f};
        constexpr float widths[] = {.06f,.146f,.166f,.148f,.077f};
        for (int j = 0; j < 5; ++j) {
            const auto& r = rings[j];
            for (int k = 0; k <= 4; ++k) {
                const float a = side*centers[j]+widths[j]*(.5f*k-1.f);
                const V along = r.at(a+.01f)-r.at(a-.01f);
                const V up = rings[j+1].at(a)-rings[j-1].at(a);
                const V normal = glm::normalize(glm::cross(along,up));
                s.vertices.push_back({r.at(a)+.0018f*normal,normal});
                const auto q = start + 5*j+k;
                if (j && k) s.indices.insert(s.indices.end(),{q-6,q-5,q-1,q-1,q-5,q});
            }
        }
    }

    void head() {
        // 下颌、颧骨、耳朵与鼻尖。眼位仍在 (0,.13,-.125)，烟色护目镜略靠前。
        loft({{.003f,.037f,.042f,Base,-.048f},{.026f,.071f,.084f,Base,-.028f},
              {.081f,.090f,.103f,Base,-.013f},{.138f,.094f,.110f,Base,-.008f},{.180f,.076f,.085f}});
        oval(Base,{0,.084f,-.113f},{.016f,.023f,.019f});
        oval(Ink,{0,.050f,-.107f},{.020f,.0025f,.004f});
        oval(Ink,{0,.085f,.035f},{.098f,.079f,.084f});
        for (float side : {-1.f,1.f}) {
            oval(Base,{side*.091f,.078f,-.008f},{.014f,.027f,.016f});
            oval(Ink,{side*.081f,.059f,-.043f},{.010f,.065f,.011f},.46f,-side*.32f);
            oval(Glass,{side*.046f,.119f,-.101f},{.055f,.032f,.029f},.06f,-side*.07f);
        }
        oval(Ink,{0,.127f,-.117f},{.029f,.009f,.010f});
        // 盔壳后包、前沿上扬。黑色胶边、银白识别条与琥珀色滚边共用截面。
        const std::initializer_list<Ring> helmet = {
              {.097f,.108f,.131f,Ink,.010f,-.052f},{.103f,.122f,.145f,Ink,.010f,-.052f},
              {.119f,.126f,.150f,Shell,.010f,-.050f},{.137f,.132f,.154f,Tape,.009f,-.041f},
              {.149f,.135f,.157f,Amber,.009f,-.038f},{.171f,.136f,.158f,Shell,.009f,-.033f},
              {.188f,.134f,.155f,Shell,.009f,-.029f},{.202f,.131f,.151f,Shell,.010f,-.024f},
              {.232f,.117f,.137f,Shell,.012f,-.015f},
              {.258f,.090f,.107f,Shell,.014f,-.008f},{.276f,.056f,.067f,Shell,.014f,-.003f},
              {.283f,.022f,.026f,Shell,.014f},{.284f,.006f,.007f,Shell,.014f}};
        loft(helmet,40);
        oval(Ink,{0,.164f,-.124f},{.120f,.011f,.081f},-.11f);
        oval(Shell,{0,.172f,-.124f},{.119f,.010f,.080f},-.11f);
        for (float side : {-1.f,1.f}) {
            vent(helmet.begin()+6,side);
            oval(Ink,{side*.127f,.124f,-.019f},{.008f,.020f,.020f});
            oval(Tape,{side*.134f,.124f,-.019f},{.003f,.011f,.011f});
        }
    }

    // 背部 OneMile 斜体 1 和速度线。沿衣身椭圆铺开，避免平面徽记边角悬空。
    void badge() {
        auto& s = pieces[size_t(Tape)];
        auto strip = [&](float x, float y, float w, float slope, float h) {
            const auto start = uint32_t(s.vertices.size());
            for (int i = 0; i <= 8; ++i) {
                for (float k : {0.f,1.f}) {
                    const float v = y + slope*i/8.f + k*h;
                    const float u = x + w*i/8.f + .25f*(v-.329f);
                    const float a = std::asin(u/.205f);
                    s.vertices.push_back({{u,v,.137f*std::cos(a)},glm::normalize(V(u/.205f,0,1.5f*std::cos(a)))});
                }
                const auto j = start+2*i;
                if (i) s.indices.insert(s.indices.end(), {j-2,j,j-1,j-1,j,j+1});
            }
        };
        strip(.013f,.276f,.034f,0,.105f);
        strip(-.025f,.333f,.039f,.025f,.023f);
        strip(-.085f,.331f,.052f,0,.014f);
        strip(-.065f,.305f,.057f,0,.014f);
    }

    void jacket() {
        loft(kCoat,kAround);
        // 立领夹克前襟的拉链和拉头，沿胸腹收放。
        auto& zip = pieces[size_t(Ink)];
        for (const Ring& r : kCoat) {
            const auto q = uint32_t(zip.vertices.size());
            const V p(0,r.y-r.dip,-r.rz-.002f);
            for (float x : {.009f,-.009f}) zip.vertices.push_back({p+V(x,0,0),V(0,0,-1)});
            if (&r != kCoat) zip.indices.insert(zip.indices.end(),{q-2,q-1,q,q,q-1,q+1});
        }
        oval(Tape,{0,.497f,-.131f},{.007f,.021f,.005f},.17f);
        loft({{.539f,.110f,.094f,Ink},{.583f,.106f,.093f,Ink},{.591f,.110f,.096f,Panel},
              {.607f,.107f,.094f,Panel},{.611f,.094f,.083f}});
        loft({{.575f,.063f,.061f,Ink},{.648f,.069f,.063f}});
        badge();
    }
};
// 把三角形沿衣料上的高度切成不同色块。分界两边共用交点和法线，
// 这样袖子转向后，胸前和背后的黄白条依然从袖笼的同一对边出发。
struct ClothPoint {
    gfx::Vertex v;
    float height;
};

void bandTriangle(CharacterPart& part, ClothPoint a, ClothPoint b, ClothPoint c) {
    ClothPoint poly[6] = {a,b,c}, high[6];
    int count = 3;
    auto cut = [&](float level, Finish finish) {
        auto& surface = part[size_t(finish)];
        const auto first = uint32_t(surface.vertices.size());
        int next = 0;
        for (int i = 0; i < count; ++i) {
            const auto& p = poly[i];
            const auto& q = poly[(i+1)%count];
            if (p.height <= level) surface.vertices.push_back(p.v);
            if (p.height >= level) high[next++] = p;
            if ((p.height-level)*(q.height-level) < 0.f) {
                const auto& lo = p.height < level ? p : q;
                const auto& hi = p.height < level ? q : p;
                const float f = (level-lo.height)/(hi.height-lo.height);
                gfx::Vertex v{glm::mix(lo.v.pos,hi.v.pos,f),glm::normalize(glm::mix(lo.v.normal,hi.v.normal,f))};
                surface.vertices.push_back(v);
                high[next++] = {v,level};
            }
        }
        for (auto k = first+2; k < surface.vertices.size(); ++k)
            surface.indices.insert(surface.indices.end(),{first,k-1,k});
        count = next;
        std::copy_n(high,count,poly);
    };
    cut(.403f,Base);
    cut(.417f,Tape);
    cut(.471f,Amber);
    cut(1.f,Panel);
}

// 从后腋沿袖笼绕一圈，经过肩顶、前腋再返回起点。与衣身取完全相同的采样点。
constexpr int kHeight = kTop-kBottom, kRim = 2*(kHeight+kSide);
gfx::Vertex armhole(int i, int side, float& height) {
    const int row = kBottom+std::clamp(std::min(i,2*kHeight+kSide-i),0,kHeight);
    const int col = kStart+std::clamp(std::min(i-kHeight,kRim-i),0,kSide);
    const Ring& r = kCoat[row];
    constexpr float dye[] = {.338f,.373f,.403f,.417f,.471f,.507f,.533f,.559f};
    height = dye[row-kBottom];
    auto v = sample(kCoat,std::end(kCoat)-1,&r,side*col,kAround);
    // 腋下是折缝。背板沿原截面接光，向下的法线只用于袖内侧。
    if (row == kBottom) {
        const float fold = glm::smoothstep(0.f,3.f,float(std::min(col-kStart,kStart+kSide-col)));
        const V inward = glm::normalize(V(.05f*side,-.078f,v.pos.z));
        v.normal = glm::normalize(glm::mix(v.normal,inward,fold));
    }
    return v;
}

void sleeve(CharacterPart& part, int sign, V elbow) {
    const V origin(.21f*sign,.447f,0), out(float(sign),0,0);
    // 把肩到肘的单位向量分解为 m*out + n*d，d 落在袖笼平面。沿胳膊的
    // 截面用 n*out - m*d 和 b 作正交基。上臂向两侧平举时 m 接近 1，
    // 仍使用完整臂长，避免用接近零的平面投影长度计算斜率。
    const V delta = elbow-origin;
    const float length = glm::length(delta);
    const V planar(0,delta.y,delta.z);
    const float projected = glm::length(planar);
    const V d = projected > 1e-5f ? planar/projected : V(0,-1,0), b(0,d.z,-d.y);
    const float m = glm::dot(delta,out)/length, n = projected/length;
    const float angle = n*std::atan2(-d.z,-d.y);
    constexpr int rows = 12;
    ClothPoint grid[rows][kRim];
    for (int i = 0; i < kRim; ++i) {
        auto& root = grid[0][i];
        root.v = armhole(i,sign,root.height);
        const V p = root.v.pos-origin;
        const V radial = glm::normalize(V(0,p.y,p.z));
        const float h = -glm::dot(radial,d), c = glm::dot(radial,b);
        const float theta = std::atan2(radial.y,radial.z);
        // 截面的外沿绕过肩峰，内沿从腋窝向肘逐步展开。尺寸单位为米。
        auto ring = [&](int j, float x, float t, float rx, float rt, float radius, float dye) {
            // 肩峰处保留圆弧，靠近肘部后每圈垂直于上臂。内收的手臂在肘部才收足。
            const float f = m < 0 && j < 7 ? m*j*j/49.f : m;
            const float lateral = glm::mix(x-.21f,t,f) + n*rx*h;
            const float along = n*t - glm::mix(rt,radius,f)*h;
            V v = origin + out*lateral + d*along + b*(radius*c);
            // 垂臂时将袖内沿平缓压扁，随胸廓收放。
            const float rib = .202f*std::sqrt(std::max(0.f,1.f-v.z*v.z/.020f));
            const float diff = rib-v.x*sign;
            v.x += sign*glm::clamp((.36f-v.y)/.055f,0.f,1.f)*.48f*(diff+std::sqrt(diff*diff+.0001f));
            grid[j][i].v.pos = v;
            // 肩头用衣身高度定色，向外逐渐改用袖管的纵向距离。
            if (j < 4) dye = glm::mix(v.y+.008f*j,dye,.23f*j);
            for (float edge : {.403f,.417f,.471f})
                if (std::abs(dye-edge) < .00015f) dye = edge;
            grid[j][i].height = dye;
        };
        const float span = length-.055f;
        ring(1,.218f,.007f,.011f,.103f,.089f,.441f+.107f*std::sin(theta+.15f*angle));
        ring(2,.234f,.037f,.030f,.093f,.084f,.412f+.100f*std::sin(theta+.42f*angle));
        ring(3,.240f,.075f,.047f,.077f,.081f,.386f+.085f*std::sin(theta+.70f*angle));
        ring(4,.237f,.113f,.056f,.052f,.076f,.339f+.059f*h);
        ring(5,.230f,glm::mix(.113f,span,.40f),.062f,.030f,.072f,.288f);
        ring(6,.221f,glm::mix(.113f,span,.77f),.065f,.011f,.067f,.249f);
        ring(7,.210f,span,.069f,0,.069f,.20f);
        ring(8,.210f,length-.038f,.062f,0,.062f,.20f);
        ring(9,.210f,length-.019f,.067f,0,.067f,.20f);
        ring(10,.210f,length+.017f,.059f,0,.059f,.20f);
        ring(11,.210f,length+.042f,.037f,0,.037f,.20f);
    }
    for (int j = 1; j < rows; ++j) {
        for (int i = 0; i < kRim; ++i) {
            const V across = grid[j][(i+1)%kRim].v.pos-grid[j][(i+kRim-1)%kRim].v.pos;
            const V along = grid[std::min(j+1,rows-1)][i].v.pos-grid[j-1][i].v.pos;
            grid[j][i].v.normal = float(sign)*glm::normalize(glm::cross(along,across));
        }
    }
    for (int j = 1; j < rows; ++j) {
        for (int i = 0; i < kRim; ++i) {
            const int k = (i+1)%kRim;
            auto emit = [&](ClothPoint u, ClothPoint v, ClothPoint w) {
                if (sign < 0) std::swap(v,w);
                if (j >= 8) u.height = v.height = w.height = .55f;
                bandTriangle(part,u,v,w);
            };
            emit(grid[j-1][i],grid[j][i],grid[j-1][k]);
            emit(grid[j-1][k],grid[j][i],grid[j][k]);
        }
    }
}
}  // namespace

void buildSleeves(CharacterPart& part, const Elbows& elbows) {
    for (auto& s : part) {
        s.vertices.clear();
        s.indices.clear();
    }
    sleeve(part,-1,elbows[0]);
    sleeve(part,1,elbows[1]);
}

const CharacterSurface& roundedBody() {
    static const CharacterSurface shape = [] {
        Tailor t;
        t.loft({{-.5f,.32f,.32f},{-.32f,.48f,.48f},{.25f,.50f,.50f},{.50f,.28f,.28f}},8);
        return std::move(t.pieces[size_t(Base)]);
    }();
    return shape;
}

CharacterPart buildCharacterPart(RigMesh mesh) {
    Tailor t;
    switch (mesh) {
    case RigMesh::Head: t.head(); break;
    case RigMesh::Jacket: t.jacket(); break;
    case RigMesh::Hip:
        t.loft({{-.070f,.113f,.097f},{-.048f,.155f,.122f},{.012f,.171f,.130f},{.073f,.156f,.112f}});
        break;
    case RigMesh::Thigh:
        t.loft({{-.467f,.036f,.040f},{-.440f,.064f,.068f},{-.394f,.070f,.076f},
                {-.335f,.068f,.072f},{-.168f,.084f,.098f},{-.040f,.093f,.111f},{.025f,.079f,.093f}});
        break;
    case RigMesh::Shin:
        t.loft({{-.400f,.043f,.050f,Ink},{-.359f,.048f,.053f},{-.350f,.058f,.059f},
                {-.317f,.054f,.057f},{-.284f,.056f,.060f},{-.155f,.065f,.073f,Base,.013f},
                {-.084f,.064f,.072f,Base,.010f},{-.020f,.064f,.063f},{.035f,.047f,.051f}});
        break;
    case RigMesh::Shoe:
        t.loft({{-.065f,.049f,.118f,Ink,-.062f},{-.059f,.057f,.128f,Tape,-.062f},
                {-.040f,.057f,.128f,Base,-.062f},{-.018f,.055f,.119f,Base,-.059f},
                {.001f,.055f,.093f,Base,-.035f},{.042f,.052f,.069f,Amber,-.009f},
                {.053f,.050f,.063f,Ink,-.009f},{.060f,.047f,.060f,Ink,-.008f}});
        break;
    case RigMesh::Sleeve:
        buildSleeves(t.pieces, Elbows{V(-.21f,.20f,0),V(.21f,.20f,0)});
        break;
    case RigMesh::Forearm:
        // 盖板转过约 70° 时从右前臂旁扫过，收紧袖口和相邻两道褶，保持腕点不变。
        t.loft({{-.278f,.037f,.038f,Ink},{-.243f,.039f,.040f,Tape},{-.230f,.041f,.042f},
                {-.221f,.046f,.047f},{-.194f,.043f,.045f},{-.165f,.047f,.049f},
                {-.087f,.054f,.057f},{-.040f,.058f,.061f,Panel},{.005f,.056f,.058f,Panel},
                {.034f,.037f,.038f,Panel}});
        break;
    case RigMesh::Glove:
        t.loft({{-.045f,.021f,.022f},{-.034f,.039f,.034f},{-.007f,.046f,.040f},
                {.020f,.043f,.041f,Ink},{.040f,.039f,.039f,Amber},{.048f,.038f,.038f}},16);
        t.oval(Ink,{0,.005f,-.030f},{.030f,.024f,.017f},-.4f);
        break;
    default: break;
    }
    return t.pieces;
}

namespace {
V swatch(size_t i, V base) {
    const V swatches[kFinishCount] = {base,{.065f,.086f,.14f},{1.f,.72f,.08f},{.97f,.97f,.91f},
                                      {.16f,.44f,.87f},{.10f,.225f,.45f},{.08f,.16f,.22f}};
    return swatches[i];
}
}

PlayerMeshes::~PlayerMeshes() {
    if (m_vao) glDeleteVertexArrays(1,&m_vao);
    if (m_vbo) glDeleteBuffers(1,&m_vbo);
    if (m_ebo) glDeleteBuffers(1,&m_ebo);
}

void PlayerMeshes::drawSleeves(const Elbows& elbows, gfx::Shader& shader, V base, float cloth) {
    // 骑行时双肘相对躯干固定。阴影和主画面复用相同姿势，只有肘点移动才更新。
    if (m_sleeves[0].indices.empty() || glm::distance(m_elbows[0],elbows[0]) > .00005f ||
        glm::distance(m_elbows[1],elbows[1]) > .00005f) {
        m_elbows = elbows;
        buildSleeves(m_sleeves,elbows);
        size_t nv = 0, ni = 0;
        for (const auto& s : m_sleeves) {
            nv += s.vertices.size();
            ni += s.indices.size();
        }
        glNamedBufferData(m_vbo,nv*sizeof(gfx::Vertex),nullptr,GL_STREAM_DRAW);
        glNamedBufferData(m_ebo,ni*sizeof(uint32_t),nullptr,GL_STREAM_DRAW);
        nv = ni = 0;
        for (const auto& s : m_sleeves) {
            if (s.indices.empty()) continue;
            glNamedBufferSubData(m_vbo,nv*sizeof(gfx::Vertex),s.vertices.size()*sizeof(gfx::Vertex),s.vertices.data());
            glNamedBufferSubData(m_ebo,ni*sizeof(uint32_t),s.indices.size()*sizeof(uint32_t),s.indices.data());
            nv += s.vertices.size();
            ni += s.indices.size();
        }
    }
    shader.set("uRoughness",cloth);
    glBindVertexArray(m_vao);
    size_t nv = 0, ni = 0;
    for (size_t i = 0; i < m_sleeves.size(); ++i) {
        const auto& s = m_sleeves[i];
        if (s.indices.empty()) continue;
        shader.set("uColor",swatch(i,base));
        glDrawElementsBaseVertex(GL_TRIANGLES,GLsizei(s.indices.size()),GL_UNSIGNED_INT,
                                 reinterpret_cast<const void*>(ni*sizeof(uint32_t)),GLint(nv));
        nv += s.vertices.size();
        ni += s.indices.size();
    }
}

void PlayerMeshes::create() {
    glCreateVertexArrays(1,&m_vao);
    glCreateBuffers(1,&m_vbo);
    glCreateBuffers(1,&m_ebo);
    glVertexArrayVertexBuffer(m_vao,0,m_vbo,0,sizeof(gfx::Vertex));
    glVertexArrayElementBuffer(m_vao,m_ebo);
    for (unsigned i : {0u,1u}) {
        glEnableVertexArrayAttrib(m_vao,i);
        glVertexArrayAttribFormat(m_vao,i,3,GL_FLOAT,GL_FALSE,i ? offsetof(gfx::Vertex,normal) : 0);
        glVertexArrayAttribBinding(m_vao,i,0);
    }
    for (size_t i = 0; i < m_pieces.size(); ++i) {
        if (RigMesh(kFirst+int(i)) == RigMesh::Sleeve) continue;
        const auto surfaces = buildCharacterPart(RigMesh(kFirst+int(i)));
        for (size_t j = 0; j < surfaces.size(); ++j) {
            const auto& s = surfaces[j];
            if (!s.indices.empty()) m_pieces[i][j].create(s.vertices,s.indices);
        }
    }
}

void PlayerMeshes::draw(RigMesh mesh, gfx::Shader& shader, glm::vec3 base, float cloth, float shell) const {
    const auto& group = m_pieces[int(mesh)-kFirst];
    for (size_t i = 0; i < group.size(); ++i) {
        if (!group[i].valid()) continue;
        const bool hard = mesh == RigMesh::Head && Finish(i) != Base && Finish(i) != Ink;
        shader.set("uRoughness", hard ? shell : cloth);
        shader.set("uColor",swatch(i,base));
        group[i].draw();
    }
}

}  // namespace game
