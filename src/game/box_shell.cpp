#include "game/box_shell.h"

#include <algorithm>
#include <glm/gtc/matrix_transform.hpp>
#include "box/box_scene.h"
#include "game/rider_rig.h"

namespace game {
namespace {
using V = glm::vec3;
using Ring = std::array<V, 8>;

// 从 +y 看逆时针。切角为零时退化成正方形，半宽为零时收成一个点。
Ring ring(float w, float y, float cut = 0) {
    const float a = w - cut;
    return {{{-a,y,w}, {a,y,w}, {w,y,a}, {w,y,-a}, {a,y,-w}, {-a,y,-w}, {-w,y,-a}, {-w,y,a}}};
}

void triangle(BoxShell::Batch& b, V a, V c, V d) {
    const V n = glm::cross(c - a, d - a);
    if (glm::dot(n, n) < 1e-16f) return;  // 收角和封底时跳过重合的边
    const auto i = static_cast<uint32_t>(b.vertices.size());
    const V normal = glm::normalize(n);
    b.vertices.insert(b.vertices.end(), {{a, normal}, {c, normal}, {d, normal}});
    b.indices.insert(b.indices.end(), {i, i + 1, i + 2});
}

// 沿外壁向上、绕过开口、沿内壁向下。箱口只连接内外两个轮廓，中心留空。
// 轮廓的第 0 条边朝车尾，单独分批，观察窗可以透过它看餐品。
void strip(BoxShell::Batch& side, const Ring& a, const Ring& c, BoxShell::Batch* rear) {
    for (size_t i = 0; i < a.size(); ++i) {
        auto& b = i == 0 && rear ? *rear : side;
        const auto j = (i + 1) % a.size();
        triangle(b, a[i], a[j], c[j]);
        triangle(b, a[i], c[j], c[i]);
    }
}

void append(BoxShell::Batch& b, const BoxShell::Batch& primitive, V pos, V size, float angle = 0) {
    const auto first = static_cast<uint32_t>(b.vertices.size());
    const glm::mat3 rot(glm::rotate(glm::mat4(1), angle, V(0, 0, 1)));
    for (const auto& v : primitive.vertices)
        b.vertices.push_back({pos + rot * (size * v.pos), rot * glm::normalize(v.normal / size)});
    for (auto i : primitive.indices) b.indices.push_back(first + i);
}
}  // namespace

glm::vec3 BoxShell::hinge(const box::BoxGeometry& g) {
    // 轴心在密封面等高处，再向车尾让出 12 mm，给转轴留空间。
    return {0, g.innerHeight * .5f, g.innerWidth * .5f + g.wallThickness + .012f};
}

glm::mat4 BoxShell::lidTransform(const box::BoxGeometry& g, float degrees) {
    const V p = hinge(g);
    return glm::translate(glm::rotate(glm::translate(glm::mat4(1), p), glm::radians(degrees), V(1,0,0)), -p);
}

glm::vec3 BoxShell::grip(const box::BoxGeometry& g, float degrees, bool moving) {
    const float r = g.innerWidth * .5f + g.wallThickness;
    const float h = g.innerHeight * .5f;
    // 手掌半宽 4 cm。右手贴住左侧盖扣，左手扶在固定护边，腕点留在箱体外。
    if (moving) return glm::vec3(lidTransform(g, degrees) * glm::vec4(-r - .059f, h + .013f, 0, 1));
    return {-r - .044f, h - .060f, -.62f * r};
}

BoxShell::Geometry BoxShell::build(const box::BoxGeometry& g) {
    Geometry mesh;
    const float w = g.innerWidth * .5f, r = w + g.wallThickness, h = g.innerHeight * .5f;
    const float floor = g.floorY();
    // 相邻轮廓共边。下护角、黄色外皮、包边、铝膜从底面连成一个开口壳体。
    Ring last = ring(0, floor - baseDepth);
    auto to = [&](Part part, Ring next, Part rear = Count) {
        strip(mesh[part], last, next, rear == Count ? nullptr : &mesh[rear]);
        last = next;
    };
    to(Trim, ring(r - .009f, floor - baseDepth, .020f));
    to(Trim, ring(r + .003f, floor - .019f, .024f));
    to(Trim, ring(r + .003f, floor + .009f, .024f));
    to(Trim, ring(r, floor + .013f, .022f));
    to(Body, ring(r, h - .022f, .022f), RearBody);
    to(Trim, ring(r + .003f, h - .019f, .024f), RearTrim);
    to(Trim, ring(r + .003f, h - .005f, .024f), RearTrim);
    to(Trim, ring(r - .002f, h, .018f), RearTrim);
    to(Trim, ring(w + .003f, h, .005f), RearTrim);
    to(Foil, ring(w, h - .003f), RearFoil);
    to(Foil, ring(w, floor), RearFoil);
    to(Foil, ring(0, floor));

    // 盖底从中心向外走。银色衬板比密封圈高 4 mm，合上时不挤占模拟空间。
    last = ring(0, h + .004f);
    to(Liner, ring(w - .010f, h + .004f, .013f));
    to(Liner, ring(w - .005f, h + .008f, .012f));
    to(Seal, ring(w + .002f, h + .008f, .006f));
    to(Seal, ring(w + .005f, h, .006f));
    to(Seal, ring(r - .002f, h, .018f));
    to(Seal, ring(r + .004f, h + .005f, .024f));
    to(Seal, ring(r + .004f, h + .010f, .024f));
    to(Lid, ring(r + .004f, h + .028f, .024f));
    to(Lid, ring(r - .008f, h + .040f, .022f));
    to(Lid, ring(r - .029f, h + .040f, .019f));
    to(Lid, ring(r - .035f, h + .035f, .016f));
    to(Lid, ring(0, h + .035f));

    Batch cube, barrel;
    gfx::Mesh::cubeData(cube.vertices, cube.indices);
    cylinderData(12, barrel.vertices, barrel.indices);
    const V pin = hinge(g);
    for (float side : {-1.f, 1.f}) {
        // 双铰链，外侧两段固定，中央轴套及上叶片跟盖旋转。
        const float x = side * w * .58f;
        for (float dx : {-.026f, .026f}) {
            append(mesh[RearTrim], barrel, pin + V(x + dx,0,0), {.019f,.019f,.019f});
            append(mesh[RearTrim], cube, {x + dx,h - .017f,r + .007f}, {.018f,.029f,.014f});
        }
        append(mesh[Pin], barrel, pin + V(x,0,0), {.031f,.018f,.018f});
        append(mesh[Seal], cube, {x,h + .014f,r + .009f}, {.030f,.019f,.012f});
        // 盖内两道压筋、车尾两根竖向护条与高对比反光带。
        append(mesh[Liner], cube, {side * w * .56f,h + .003f,0}, {.012f,.004f,1.43f * w});
        append(mesh[RearTrim], cube, {side * w * .82f,-.004f,r + .002f}, {.017f,2*h - .030f,.006f});
        append(mesh[Reflector], cube, {side * (r + .001f),-.54f*h,0}, {.003f,.13f*h,1.73f*w});
        append(mesh[Trim], cube, {side * (r + .004f),h - .036f,0}, {.010f,.047f,.069f});
        append(mesh[Seal], cube, {side * (r + .010f),h + .013f,0}, {.022f,.020f,.092f});
    }
    append(mesh[RearReflector], cube, {0,-.54f*h,r + .001f}, {1.49f*w,.13f*h,.003f});
    // 车尾的斜体数字 1 和两道短线用实体色块拼出，远景也有清楚的轮廓。
    const float u = std::min(w,h);
    auto mark = [&](float x, float y, float a, float b, float angle, float depth) {
        append(mesh[RearTrim], cube, {x*u,y*u,r + depth}, {a*u,b*u,.003f}, angle);
    };
    mark(.125f,.14f,.18f,.61f,-.20f,.0014f);
    mark(.004f,.28f,.36f,.14f,.53f,.0017f);
    mark(-.335f,.07f,.41f,.065f,.11f,.0014f);
    mark(-.25f,-.073f,.30f,.065f,.11f,.0014f);
    return mesh;
}

void BoxShell::prepare(const box::BoxGeometry& g) {
    if (g.innerWidth == m_width && g.innerHeight == m_height) return;
    const auto data = build(g);
    for (size_t i = 0; i < data.size(); ++i)
        m_mesh[i].emplace().create(data[i].vertices, data[i].indices);
    m_width = g.innerWidth;
    m_height = g.innerHeight;
}

}  // namespace game
