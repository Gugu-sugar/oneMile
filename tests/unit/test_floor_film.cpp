#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "box/floor_film.h"

using box::FloorFilm;
using box::FloorFilmParams;
using box::FloorReliefParams;
using box::StainSplat;

namespace {
constexpr double kHalf = 0.2, kDt = 1.0 / 120.0;
const glm::dvec3 kRest(0.0, -9.81, 0.0);

FloorReliefParams flat() {
    FloorReliefParams r;
    r.rms = 0.0;
    r.pinVar = 0.0;  // 表面处处一样：对称性好检查
    return r;
}
StainSplat splat(glm::vec2 pos, double ml, float sigma = 0.009f) {
    StainSplat s;
    s.pos = pos;
    s.sigmaAlong = s.sigmaAcross = sigma;
    s.volume = static_cast<float>(ml * 1e-6);
    return s;
}
FloorFilm makeFilm(const FloorReliefParams& r = flat(), double solidR = 0.0) {
    FloorFilm f;
    f.reset(128, kHalf, r, [solidR](double x, double z) { return x * x + z * z < solidR * solidR; });
    return f;
}
bool finite(const FloorFilm& f) {
    return std::all_of(f.depth().begin(), f.depth().end(), [](double h) { return std::isfinite(h); });
}
}  // namespace

TEST_CASE("箱底液膜：斑点按没被挡住的格子归一化，体积一点不丢") {
    FloorFilm f = makeFilm(flat(), 0.086);
    f.addSplat(splat({0.09f, 0.0f}, 3.0));       // 一半伸进碗脚
    f.addSplat(splat({0.199f, -0.199f}, 2.0));   // 角落，大部分在箱外
    f.addSplat(splat({0.0f, 0.0f}, 1.0, 0.001f));  // 整块在碗脚里：放进最近的空格
    CHECK(f.volume() == doctest::Approx(6e-6).epsilon(1e-6));  // float 体积换算的误差
    for (size_t c = 0; c < f.depth().size(); ++c)
        if (f.solidMask()[c]) CHECK(f.depth()[c] == 0.0);
}

TEST_CASE("箱底液膜：随机等效重力跑 10 s，体积守恒、不进障碍、不为负、湿过的不变干") {
    FloorFilm f = makeFilm(FloorReliefParams{}, 0.086);
    const FloorFilmParams p;
    f.addSplat(splat({0.12f, 0.05f}, 20.0, 0.012f));
    f.addSplat(splat({-0.1f, -0.13f}, 8.0));
    const double v0 = f.volume();
    std::vector<double> maxH(f.depth().size(), 0.0);
    uint64_t s = 12345;
    const auto rnd = [&s] {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<double>(s >> 11) / 9007199254740992.0 - 0.5;
    };
    glm::dvec3 g = kRest;
    double wetPrev = f.wetArea();
    bool ok = true;
    for (int k = 0; k < 1200; ++k) {
        if (k % 60 == 0) g = glm::dvec3(12.0 * rnd(), -9.81 + 10.0 * rnd(), 12.0 * rnd());
        if (k == 600) f.addSplat(splat({-0.15f, 0.15f}, 5.0));
        f.step(g, kDt, p);
        if (f.wetArea() < wetPrev) ok = false;
        wetPrev = f.wetArea();
        for (size_t c = 0; c < maxH.size(); ++c) {
            const double h = f.depth()[c];
            if (h < -1e-15 || (f.solidMask()[c] && h != 0.0)) ok = false;
            if (maxH[c] > p.hPin && h < p.hPin * (1.0 - 1e-9)) ok = false;  // 流过的地方至少留 h_pin
            maxH[c] = std::max(maxH[c], h);
        }
    }
    CHECK(ok);
    CHECK(finite(f));
    CHECK(std::abs(f.volume() - (v0 + 5e-6)) / v0 < 1e-6);  // 后加的 5 mL 也是 float 换算的
    CHECK(f.peak() > 0.0);
}

TEST_CASE("箱底液膜：守恒精确到机器精度（不经过 float 换算）") {
    FloorFilm f = makeFilm(flat(), 0.05);
    const FloorFilmParams p;
    for (int j = 80; j < 100; ++j)
        for (int i = 80; i < 100; ++i) f.setDepth(i, j, 3e-3);
    const double v0 = f.volume();
    for (int k = 0; k < 1200; ++k) f.step({std::sin(k * 0.01) * 6.0, -9.81, std::cos(k * 0.013) * 6.0}, kDt, p);
    CHECK(std::abs(f.volume() - v0) / v0 < 1e-9);
}

TEST_CASE("箱底液膜：平地静止，一摊汤摊到约 h_adv 厚就停住") {
    FloorFilm f = makeFilm();
    const FloorFilmParams p;
    // 和游戏里一样一点一点落下来（A+ 的液滴每颗零点零几 mL）：2 s 落 20 mL。一下子倒一大坨会像溃坝一样冲开，摊得更薄
    double areaAt8 = 0.0;
    for (int k = 0; k < 1200; ++k) {
        if (k < 240) f.addSplat(splat({0.0f, 0.0f}, 20.0 / 240.0));
        f.step(kRest, kDt, p);
        if (k == 959) areaAt8 = f.wetArea();
    }
    MESSAGE("平地静止 10 s：平均流速 " << f.meanSpeed() * 1e3 << " mm/s，最大 " << f.maxSpeed() * 1e3 << " mm/s");
    CHECK(f.meanSpeed() < 1e-3);
    CHECK(f.wetArea() == doctest::Approx(areaAt8).epsilon(0.02));
    // 平均厚度（体积 / 湿面积）在 h_adv 附近：比 h_pin 厚得多，又没有堆成柱子
    const double meanH = f.volume() / f.wetArea();
    MESSAGE("平地一摊 20 mL：湿面积 " << f.wetArea() * 1e4 << " cm²，平均厚 " << meanH * 1e3 << " mm，最厚 " << f.peak() * 1e3 << " mm");
    CHECK(meanH > 0.4 * p.hAdv);  // 前沿那格攒到 h_adv 才往前推一格，推完两格各一半：停下时约 h_adv / 2
    CHECK(meanH < 2.5 * p.hAdv);
    const glm::dvec2 c = f.centroid();
    CHECK(std::abs(c.x) < 2e-3);
    CHECK(std::abs(c.y) < 2e-3);
}

TEST_CASE("箱底液膜：一小滴比 h_adv 薄，不往外爬") {
    FloorFilm f = makeFilm();
    const FloorFilmParams p;
    f.addSplat(splat({0.0f, 0.0f}, 0.05, 0.006f));  // 峰值约 0.22 mm < h_adv
    const double area0 = f.wetArea();
    for (int k = 0; k < 600; ++k) f.step({0.0, -9.81, -3.0}, kDt, p);
    CHECK(f.wetArea() == doctest::Approx(area0));
}

TEST_CASE("箱底液膜：刹车（g_eff 朝 -z）时往前流、贴前壁堆起来") {
    FloorFilm f = makeFilm();
    const FloorFilmParams p;
    f.addSplat(splat({0.0f, 0.05f}, 30.0, 0.015f));
    for (int k = 0; k < 240; ++k) f.step({0.0, -9.81, -5.0}, kDt, p);
    MESSAGE("刹车 2 s：重心 z " << f.centroid().y * 100 << " cm，最厚 " << f.peak() * 1e3 << " mm，平均流速 " << f.meanSpeed() * 1e3 << " mm/s，小步 " << f.lastSubsteps());
    CHECK(f.centroid().y < -0.1);
    // 最厚的格子在前壁那一排附近
    const auto& h = f.depth();
    const size_t at = static_cast<size_t>(std::max_element(h.begin(), h.end()) - h.begin());
    CHECK(static_cast<int>(at) / f.size() < 4);
}

TEST_CASE("箱底液膜：绕开障碍物，挡住的格子里一直没有液体") {
    FloorFilm f = makeFilm(flat(), 0.06);
    const FloorFilmParams p;
    f.addSplat(splat({0.0f, 0.12f}, 25.0, 0.015f));
    for (int k = 0; k < 480; ++k) f.step({0.0, -9.81, -6.0}, kDt, p);  // 正对着障碍物冲
    for (size_t c = 0; c < f.depth().size(); ++c)
        if (f.solidMask()[c]) CHECK(f.depth()[c] == 0.0);
    CHECK(f.centroid().y < -0.05);  // 绕过去了
}

TEST_CASE("箱底液膜：大加速度、厚积水不发散") {
    FloorFilm f = makeFilm();
    FloorFilmParams p;
    p.nu = 1e-6;  // 像水一样稀：最容易振荡
    for (int j = 40; j < 90; ++j)
        for (int i = 40; i < 90; ++i) f.setDepth(i, j, 6e-3);
    const double v0 = f.volume();
    int maxSub = 0;
    for (int k = 0; k < 1200; ++k) {
        const double s = (k / 30) % 2 ? 1.0 : -1.0;  // 每 0.25 s 左右来回甩
        f.step({15.0 * s, -30.0, 8.0 * s}, kDt, p);
        maxSub = std::max(maxSub, f.lastSubsteps());
    }
    CHECK(finite(f));
    CHECK(f.peak() < 0.05);
    CHECK(maxSub <= p.maxSubsteps);
    CHECK(std::abs(f.volume() - v0) / v0 < 1e-9);
}

TEST_CASE("箱底液膜：箱底有起伏时，汤积在低处") {
    FloorReliefParams r;
    r.rms = 1e-3;
    r.scale = 0.05;
    FloorFilm f = makeFilm(r);
    const FloorFilmParams p;
    f.addSplat(splat({0.0f, 0.0f}, 15.0, 0.02f));
    for (int k = 0; k < 1200; ++k) f.step(kRest, kDt, p);
    double hb = 0.0, hs = 0.0;
    for (size_t c = 0; c < f.depth().size(); ++c) {
        hb += f.depth()[c] * f.ground()[c];
        hs += f.depth()[c];
    }
    // 液体所在处的平均地面高度明显低于箱底的平均（0）
    CHECK(hb / hs < -0.2 * r.rms);
}

TEST_CASE("箱底液膜：同样的输入两次结果逐位相同") {
    const auto run = [] {
        FloorFilm f = makeFilm(FloorReliefParams{}, 0.086);
        const FloorFilmParams p;
        f.addSplat(splat({0.11f, -0.02f}, 12.0));
        for (int k = 0; k < 600; ++k) f.step({4.0 * std::sin(k * 0.05), -9.81, -3.0}, kDt, p);
        return f.depth();
    };
    CHECK(run() == run());
}

TEST_CASE("箱底液膜：刹车后停下，流速很快降下来、小步数回到 1–2") {
    FloorFilm f = makeFilm(FloorReliefParams{}, 0.086);
    const FloorFilmParams p;
    for (int k = 0; k < 240; ++k) {
        if (k < 60) f.addSplat(splat({0.0f, -0.1f}, 0.5, 0.012f));
        f.step({0.0, -9.81, -5.0}, kDt, p);
    }
    for (int k = 0; k < 360; ++k) f.step(kRest, kDt, p);
    MESSAGE("停下 3 s：最大流速 " << f.maxSpeed() * 1e3 << " mm/s，平均 " << f.meanSpeed() * 1e3 << " mm/s，小步 " << f.lastSubsteps());
    CHECK(f.maxSpeed() < 0.2);
    CHECK(f.lastSubsteps() <= 2);
}
