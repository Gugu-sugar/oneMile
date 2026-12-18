#include <doctest/doctest.h>
#include <map>
#include "box/box_scene.h"
#include "game/box_shell.h"

#include "game/character_mesh.h"

using namespace game;

TEST_CASE("T030 玩家网格：索引、单位法线、非退化三角形和鞋底高度") {
    for (int i = int(RigMesh::Head); i < int(RigMesh::Count); ++i) {
        const auto part = buildCharacterPart(RigMesh(i));
        CAPTURE(i);
        REQUIRE_FALSE(part[size_t(Finish::Base)].indices.empty());
        float lowest = 1.f;
        for (const auto& s : part) {
            REQUIRE(s.indices.size()%3 == 0);
            for (const auto& v : s.vertices) {
                REQUIRE(std::abs(glm::length(v.normal)-1.f) < .0001f);
                REQUIRE(glm::length(v.pos) < 1.f);
                lowest = std::min(v.pos.y,lowest);
            }
            for (auto id : s.indices) REQUIRE(id < s.vertices.size());
            for (size_t j = 0; j < s.indices.size(); j += 3) {
                const auto& a = s.vertices[s.indices[j]];
                const auto& b = s.vertices[s.indices[j+1]];
                const auto& c = s.vertices[s.indices[j+2]];
                const auto n = glm::cross(b.pos-a.pos,c.pos-a.pos);
                REQUIRE(glm::dot(n,a.normal+b.normal+c.normal) > 1e-10f);
            }
        }
        if (i == int(RigMesh::Shoe)) CHECK(lowest == doctest::Approx(-.065f));
    }
}

TEST_CASE("T030 夹克袖笼与上臂共边，黄白条从后背经双肩连到胸前") {
    const auto coat = buildCharacterPart(RigMesh::Jacket);
    const auto sleeve = buildCharacterPart(RigMesh::Sleeve);
    // 按空间位置统计边，颜色拆分后仍要配对。两端都落在袖笼上的边应正反各一次。
    using Point = std::array<float,3>;
    using Edge = std::pair<Point,Point>;
    auto edges = [](const CharacterPart& mesh) {
        std::map<Edge,int> result;
        for (const auto& s : mesh) {
            for (size_t j=0; j<s.indices.size(); ++j) {
                auto p = s.vertices[s.indices[j]].pos;
                auto q = s.vertices[s.indices[j-j%3+(j+1)%3]].pos;
                Point a{p.x,p.y,p.z}, b{q.x,q.y,q.z};
                if (a < b) ++result[{a,b}];
                else --result[{b,a}];
            }
        }
        return result;
    };
    const auto bodyEdges = edges(coat);
    auto armEdges = edges(sleeve);
    int joined = 0;
    for (auto& [edge,n] : bodyEdges) {
        if (!n || !armEdges.contains(edge)) continue;
        REQUIRE(n == -armEdges.at(edge));
        ++joined;
    }
    // 两边的袖笼各有 34 条边。上臂末端的开口藏在前臂内。
    CHECK(joined == 2*(10+7+10+7));
    float left = 0, right = 0;
    for (auto& mesh : {&coat,&sleeve}) {
        const auto& gold = (*mesh)[size_t(Finish::Amber)];
        const auto& white = (*mesh)[size_t(Finish::Tape)];
        for (const auto& v : gold.vertices) {
            for (const auto& w : white.vertices) {
                if (v.pos != w.pos) continue;
                REQUIRE(v.normal == w.normal);
                left = std::min(left,v.pos.x);
                right = std::max(right,v.pos.x);
                break;
            }
        }
    }
    CHECK(left <= -.28f);
    CHECK(right >= .28f);
}

TEST_CASE("T030 骑行和开盖时上臂截面随肘转动，肩片不翻面") {
    RiderRig rig;
    CharacterPart sleeves;
    box::BoxGeometry g;
    g.innerWidth = .4f;
    g.innerHeight = .38f;
    std::vector<glm::vec3> pose;
    for (int step=-1; step<=200; ++step) {
        glm::mat4 torso(1);
        Elbows elbows{};
        int count = 0;
        auto collect = [&](RigMesh mesh, const glm::mat4& model, int) {
            if (mesh == RigMesh::Jacket) torso = model;
            if (mesh == RigMesh::Forearm) elbows[count++] = glm::vec3(model[3]);
        };
        if (step < 0) {
            rig.posePlayer(0,0,1,{0,-1,0},pose);
            rig.emit(glm::mat4(1),pose,RiderRig::kPlayer,collect);
        } else {
            const float p = step/200.f;
            glm::vec3 shift;
            float lid;
            rig.poseSettle(p,pose,shift,lid);
            RiderRig::Contact contact;
            contact.weight = glm::smoothstep(.53f,.65f,p);
            for (int j=0; j<2; ++j)
                contact.hand[j] = glm::vec3(0,1,.15f) + BoxShell::grip(g,110*lid,j==1);
            rig.emitSettle(glm::mat4(1),pose,shift,collect,&contact);
        }
        REQUIRE(count == 2);
        for (auto& e : elbows) e = glm::vec3(glm::inverse(torso)*glm::vec4(e,1));
        buildSleeves(sleeves,elbows);
        float worst = 1, extent = 0;
        size_t triangles = 0;
        glm::vec3 at{};
        for (const auto& s : sleeves) {
            triangles += s.indices.size()/3;
            for (const auto& v : s.vertices) extent = std::max(extent,std::abs(v.pos.x));
            for (size_t j=0; j<s.indices.size(); j+=3) {
                const auto& a = s.vertices[s.indices[j]];
                const auto& b = s.vertices[s.indices[j+1]];
                const auto& c = s.vertices[s.indices[j+2]];
                auto n = glm::cross(b.pos-a.pos,c.pos-a.pos);
                float area = glm::dot(n,a.normal+b.normal+c.normal);
                if (area < worst) { worst = area; at = a.pos; }
            }
        }
        INFO("step ",step,", at ",at.x," ",at.y," ",at.z,", elbow ",elbows[1].x," ",elbows[1].y," ",elbows[1].z);
        CHECK(worst > 0);
        // 平举时肘点可能接近袖笼的法线方向。最外缘不应远超肘点和肩峰。
        CHECK(extent < std::max({.21f,-elbows[0].x,elbows[1].x})+.10f);
        if (step < 0 || step == 200) MESSAGE("上臂双袖 step=",step,", tris=",triangles);
    }
}

TEST_CASE("T030 只给玩家装配曲面，双手握住车把，箱内镜头排除人物") {
    RiderRig rig;
    std::vector<glm::vec3> e;
    rig.posePlayer(0,0,1,{0,-1,0},e);
    int hands = 0;
    rig.emit(glm::mat4(1),e,RiderRig::kPlayer,[&](RigMesh mesh, const glm::mat4& model, int) {
        if (mesh != RigMesh::Glove) return;
        const glm::vec3 grip(hands++ == 0 ? -.27f : .27f,1.12f,-1.03f);
        CHECK(glm::distance(grip,glm::vec3(model[3])) < .0001f);
    });
    CHECK(hands == 2);
    auto original = [](RigMesh mesh, const glm::mat4&, int) { CHECK(int(mesh) < int(RigMesh::Head)); };
    rig.emitBike(glm::mat4(1),e,original);
    rig.emit(glm::mat4(1),e,RiderRig::kNpc | RiderRig::kMid | RiderRig::kFar,original);
}
