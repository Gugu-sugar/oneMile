#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include "box/box_scene.h"
#include "game/box_shell.h"
#include "game/character_mesh.h"
#include "game/rider_rig.h"
#include "core/tuning.h"

namespace {
using Shell = game::BoxShell;

// 竖直向下看，投影到 xz 后用重心坐标求射线穿过的最高表面。
// 不依赖着色器、背面剔除或特定截图，能直接发现挡在箱口的实心板。
float topAt(const Shell::Geometry& mesh, int start, int end, glm::vec2 p) {
    float top = -10;
    auto xz = [](glm::vec3 v) { return glm::vec2(v.x, v.z); };
    auto cross = [](glm::vec2 a, glm::vec2 b) { return a.x * b.y - b.x * a.y; };
    for (int part = start; part < end; ++part) {
        const auto& b = mesh[part];
        for (size_t i = 0; i < b.indices.size(); i += 3) {
            const auto a = b.vertices[b.indices[i]].pos;
            const auto u = b.vertices[b.indices[i+1]].pos - a;
            const auto v = b.vertices[b.indices[i+2]].pos - a;
            const float det = cross(xz(u), xz(v));
            if (std::abs(det) < 1e-10f) continue;
            const float s = cross(p - xz(a), xz(v)) / det;
            const float t = cross(xz(u), p - xz(a)) / det;
            if (s >= -1e-5f && t >= -1e-5f && s + t <= 1.00001f)
                top = std::max(top, a.y + s * u.y + t * v.y);
        }
    }
    return top;
}
}  // namespace

TEST_CASE("T027a 外壳按内腔尺寸建模，箱口无遮挡，盖合上覆盖整个内腔") {
    for (const auto size : {glm::vec2(.20f,.20f), glm::vec2(.40f,.38f), glm::vec2(.80f,.55f)}) {
        box::BoxGeometry g;
        g.innerWidth = size.x;
        g.innerHeight = size.y;
        const auto mesh = Shell::build(g);
        for (const auto& batch : mesh) {
            REQUIRE_FALSE(batch.indices.empty());
            REQUIRE(batch.indices.size() % 3 == 0);
            REQUIRE(*std::max_element(batch.indices.begin(), batch.indices.end()) < batch.vertices.size());
            bool valid = true;
            for (size_t i = 0; i < batch.indices.size(); i += 3) {
                const auto& a = batch.vertices[batch.indices[i]];
                const auto& b = batch.vertices[batch.indices[i+1]];
                const auto& c = batch.vertices[batch.indices[i+2]];
                const auto n = glm::normalize(glm::cross(b.pos - a.pos, c.pos - a.pos));
                valid &= glm::dot(n, a.normal) > .999f;
            }
            CHECK(valid);
        }
        const float w = .5f * size.x;
        for (float x : {-.95f, 0.f, .95f}) {
            for (float z : {-.95f, 0.f, .95f}) {
                const glm::vec2 p(x*w, z*w);
                CHECK(topAt(mesh, 0, Shell::Lid, p) == doctest::Approx(g.floorY()));
                CHECK(topAt(mesh, Shell::Lid, Shell::Count, p) > .5f * size.y);
            }
        }
        CHECK(topAt(mesh, 0, Shell::Lid, {w + .01f, 0}) == doctest::Approx(.5f * size.y));
    }
}

TEST_CASE("T027a 盖板、密封圈和内衬共轴，扫过整个可调角度不切入箱体") {
    const box::BoxGeometry g;
    const auto mesh = Shell::build(g);
    const auto pivot = Shell::hinge(g);
    const float rear = .5f * g.innerWidth + g.wallThickness;
    for (int degrees = 0; degrees <= 160; ++degrees) {
        const auto m = Shell::lidTransform(g, static_cast<float>(degrees));
        const glm::vec3 pin = pivot + glm::vec3(.11f,0,0);
        REQUIRE(glm::distance(glm::vec3(m * glm::vec4(pin,1)), pin) < 1e-6f);
        bool clear = true;
        for (auto part : {Shell::Lid, Shell::Seal, Shell::Liner, Shell::Pin}) {
            for (const auto& v : mesh[part].vertices) {
                const auto p = m * glm::vec4(v.pos, 1);
                clear &= p.y >= pivot.y - 1e-6f || p.z > rear;
            }
        }
        CHECK(clear);
    }
    const glm::vec4 edge(0, pivot.y, -rear, 1);
    const auto raised = Shell::lidTransform(g, 90) * edge;
    CHECK(raised.y == doctest::Approx(pivot.y + pivot.z + rear));
    CHECK(raised.z == doctest::Approx(pivot.z));
    CHECK(glm::distance(Shell::lidTransform(g, 0) * edge, edge) < 1e-6f);
}

TEST_CASE("T027b 掀盖手腕跟随真实铰链，头部视点随车转动") {
    game::RiderRig rig;
    box::BoxGeometry g;
    g.innerWidth = .4f;
    g.innerHeight = .38f;
    const glm::vec3 center(0,1,.15f);
    const auto root = glm::rotate(glm::translate(glm::mat4(1), glm::vec3(20,0,-7)),1.2f,glm::vec3(0,1,0));
    const auto sleeve = game::buildCharacterPart(game::RigMesh::Forearm);
    std::vector<glm::vec3> angles;
    for (int i=0; i<=100; ++i) {
        glm::vec3 offset;
        float lid;
        rig.poseSettle(.65f + .35f*(i/100.f), angles, offset, lid);
        game::RiderRig::Contact c;
        c.weight = 1;
        for (int j=0; j<2; ++j) c.hand[j] = center + Shell::grip(g,110*lid,j==1);
        // 将前臂顶点逆变换回合盖时的箱体坐标，排除袖口穿入盖板的情况。
        const auto unlid = glm::inverse(Shell::lidTransform(g,110*lid));
        const float edge = .5f*g.innerWidth+g.wallThickness+.004f;
        float penetration = 0;
        rig.emitSettle(glm::mat4(1),angles,offset,[&](auto mesh,const glm::mat4& m,int){
            if (mesh != game::RigMesh::Forearm) return;
            for (const auto& surface : sleeve) for (const auto& v : surface.vertices) {
                const auto p = unlid * glm::vec4(glm::vec3(m*glm::vec4(v.pos,1))-center,1);
                penetration = std::max(penetration, std::min({edge-std::abs(p.x), edge-std::abs(p.z),
                    p.y-.5f*g.innerHeight, .5f*g.innerHeight+.040f-p.y}));
            }
        },&c);
        INFO("sample ",i,", lid ",lid);
        CHECK(penetration == 0.f);
        const auto eye = rig.eyePosition();
        CHECK(eye.y > center.y + .5f*g.innerHeight);
        std::vector<glm::vec3> hands;
        int heads = 0;
        rig.emitSettle(root,angles,offset,[&](auto mesh,const glm::mat4& m,int){
            if (mesh == game::RigMesh::Head) ++heads;
            if (mesh == game::RigMesh::Glove) hands.emplace_back(m[3]);
        },&c);
        REQUIRE(heads == 1);
        REQUIRE(hands.size() == 2);
        CHECK(glm::distance(rig.eyePosition(),glm::vec3(root*glm::vec4(eye,1))) < .0001f);
        for (int j=0; j<2; ++j)
            CHECK(glm::distance(hands[j],glm::vec3(root*glm::vec4(c.hand[j],1))) < .0001f);
    }
}

TEST_CASE("T027b 观察相机从骑手一侧看向箱底，完整容纳箱口与底角") {
    auto& t = core::Tuning::instance();
    const auto saved = t;
    t.setOverride("boxview.cam_dist",1.15);
    t.setOverride("boxview.cam_pitch",65);
    t.setOverride("boxview.fov",40);
    t.setOverride("settle.box_shift_x",-.003);
    t.setOverride("settle.box_pitch",60.147);
    t.setOverride("settle.box_dist",.976);
    t.setOverride("settle.box_fov",25.922);
    for (float aspect : {.8f,1.f,1.45f,2.f}) for (float width : {.2f,.4f,.8f}) {
        box::BoxGeometry g;
        g.innerWidth = width;
        const float r = width*.5f + g.wallThickness, h = g.innerHeight*.5f;
        auto cam = box::BoxScene::inspectionCamera(g,{-.16f,.55f,0},aspect,1,0);
        CHECK(cam.eye.x < 0);
        CHECK(cam.eye.y > h);
        for (float x : {-r,r}) for (float y : {-h,h}) for (float z : {-r,r}) {
            const auto q = cam.proj(aspect)*cam.view()*glm::vec4(x,y,z,1);
            CHECK(std::abs(q.x) < q.w);
            CHECK(std::abs(q.y) < q.w);
            CHECK(std::abs(q.z) < q.w);
        }
    }
    t = saved;
}

TEST_CASE("T027b 下车和走向车尾保持骑行光，只有盖板显现时短暂变暗") {
    using Scene = box::BoxScene;
    auto light = [](float v) { return Scene::inspectionLight(v,.18f,1.35f,false); };
    for (float fade : {.05f,.3f,1.f}) {
        for (int i=0; i<=100; ++i) {
            const float t = i/100.f;
            CHECK(light(Scene::lidVisibility(0,t,fade)) == 1.f);
            CHECK(light(Scene::lidVisibility(t,0,fade)) == 1.f);
            CHECK(Scene::inspectionLight(t,.18f,1.35f,true) >= 1.f);
        }
        CHECK(light(Scene::lidVisibility(1,1,fade)) == doctest::Approx(1.35f));
    }
    int dimSteps = 0;
    for (int i=0; i<=120; ++i) {
        const float t = i/120.f;
        const float k = glm::smoothstep(0.f,1.957f*.35f,t);
        const float v = Scene::lidVisibility(t,k,.3f);
        if (light(v) < .95f) {
            CHECK(v > 0.f);
            CHECK(v < 1.f);
            ++dimSteps;
        }
    }
    CHECK(dimSteps > 0);
    CHECK(dimSteps <= 20); // 默认 120 Hz 下不超过 1/6 s
}

TEST_CASE("T027b 右下窗完整取景，尾灯固定、后轮胎纹滚动") {
    auto& t = core::Tuning::instance();
    const auto saved = t;
    t.setOverride("boxview.tail_pitch",48);
    t.setOverride("boxview.tail_yaw",0);
    t.setOverride("boxview.tail_dist",1.15);
    t.setOverride("settle.box_shift_x",-.003);
    t.setOverride("settle.box_pitch",60.147);
    t.setOverride("settle.box_dist",.976);
    t.setOverride("settle.box_fov",25.922);
    const box::BoxGeometry g;
    const float aspect = 610.f/552.f;
    auto cam = box::BoxScene::inspectionCamera(g,{-.16f,.55f,0},aspect,0,0,true);
    const auto vp = cam.proj(aspect)*cam.view();
    auto ndc = [&](glm::vec3 point) {
        const auto q = vp * glm::vec4(point,1);
        return glm::vec3(q) / q.w;
    };
    float width = 0;
    const auto shell = Shell::build(g);
    for (const auto& v : shell[Shell::Body].vertices) {
        const auto p = ndc(v.pos);
        width = std::max(width, std::abs(p.x));
        CHECK(std::abs(p.y) < 1.f);
    }
    CHECK(width > .69f);
    CHECK(width < .80f);
    game::RiderRig rig;
    std::vector<glm::vec3> angles;
    glm::vec3 lamp[2]{}, tread[2]{};
    for (int i=0; i<2; ++i) {
        rig.posePlayer(.8f*i, 0, 1, {0,-1,0}, angles);
        int visible = 0;
        rig.emitBike(glm::mat4(1),angles,[&](auto,const glm::mat4& world,int color) {
            const auto p = glm::vec3(world[3]) - glm::vec3(0,1,.15f);
            if (color == game::kColTail) lamp[i] = p;
            if (color == game::kColTread) {
                tread[i] = p;
                const auto q = ndc(p);
                if (q.y < ndc(lamp[i]).y && q.y > -1.f && std::abs(q.x)<1.f) ++visible;
            }
        });
        CHECK(visible > 0);
        CHECK(ndc(lamp[i]).y > -1.f);
        CHECK(ndc(lamp[i]).y < -.6f);
    }
    CHECK(glm::distance(lamp[0],lamp[1]) < 1e-6f);
    CHECK(glm::distance(tread[0],tread[1]) > .1f);
    t = saved;
}
