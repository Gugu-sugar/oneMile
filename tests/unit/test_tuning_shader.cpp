#include <doctest/doctest.h>

#include "core/tuning.h"
#include "gfx/shader.h"

using core::Tuning;

TEST_CASE("tuning：文件里的值优先，元数据以代码为准，缺的参数补默认值") {
    Tuning t;
    std::string err;
    REQUIRE(t.loadFromString(R"({"car":{"accel":{"value":4.5,"min":0,"max":9,"desc":"旧说明"}}})", err));
    CHECK(t.def("car.accel", 3.0, 0.0, 10.0, "新说明") == 4.5);  // 值来自文件
    CHECK(t.entries()["car.accel"].max == 10.0);                 // 范围来自代码
    CHECK(t.entries()["car.accel"].desc == "新说明");
    CHECK(t.def("car.brake", 5.0, 0.0, 20.0, "刹车") == 5.0);    // 文件里没有 → 默认值
    CHECK(t.f("car.brake") == 5.0);
}

TEST_CASE("tuning：序列化往返，颜色和 _owner 保留") {
    Tuning a;
    a.def("x.speed", 1.25, 0, 5, "速度");
    a.defColor("x.tint", {0.1, 0.2, 0.3}, "颜色");
    a.entries()["x.speed"].value[0] = 2.5;
    a.markEdited("x.speed");
    CHECK(a.dirty());
    REQUIRE(a.save());  // 没绑定文件：只更新标记
    CHECK(a.entries()["x.speed"].humanOwned);
    CHECK_FALSE(a.entries()["x.tint"].humanOwned);

    const std::string text = a.toJsonString();
    CHECK(text.find("\"_owner\": \"human\"") != std::string::npos);

    Tuning b;
    std::string err;
    REQUIRE(b.loadFromString(text, err));
    CHECK(b.f("x.speed") == 2.5);
    CHECK(b.entries()["x.speed"].humanOwned);
    CHECK(b.color("x.tint")[2] == 0.3);
    CHECK(a.hash() == b.hash());  // 值相同 → 哈希相同
}

TEST_CASE("tuning：坏 JSON 不覆盖旧值；改值后哈希变化") {
    Tuning t;
    t.def("a.b", 1.0, 0, 2, "");
    const std::string h1 = t.hash();
    std::string err;
    CHECK_FALSE(t.loadFromString("{ 这不是 json", err));
    CHECK_FALSE(err.empty());
    CHECK(t.f("a.b") == 1.0);
    CHECK(t.hash() == h1);
    REQUIRE(t.loadFromString(R"({"a":{"b":{"value":1.5}}})", err));
    CHECK(t.f("a.b") == 1.5);
    CHECK(t.hash() != h1);
}

TEST_CASE("tuning：--set 覆盖优先于文件，不写回，热重载冲不掉；没有覆盖时哈希不变（Q40）") {
    Tuning t;
    std::string err;
    REQUIRE(t.loadFromString(R"({"cars":{"enabled":{"value":1}}})", err));
    t.def("cars.count", 40, 0, 100, "");
    const std::string h0 = t.hash();
    t.setOverride("cars.enabled", 0);
    CHECK(t.def("cars.enabled", 1, 0, 1, "开关") == 0.0);  // 构造函数里 def 的返回值也是覆盖值
    CHECK(t.f("cars.enabled") == 0.0);
    CHECK(t.f("cars.count") == 40.0);                       // 没覆盖的照旧
    CHECK(t.entries()["cars.enabled"].value[0] == 1.0);     // 文件里的值没动
    CHECK(t.toJsonString().find("\"value\": 0") == std::string::npos);  // save 不会写回覆盖值
    REQUIRE(t.loadFromString(R"({"cars":{"enabled":{"value":1}}})", err));  // 模拟热重载
    CHECK(t.f("cars.enabled") == 0.0);
    CHECK(t.hash() != h0);  // 覆盖改变了实际生效的参数 → 哈希要变

    Tuning u;  // 没覆盖 vs 覆盖成同样的值
    REQUIRE(u.loadFromString(R"({"cars":{"enabled":{"value":1}}})", err));
    u.def("cars.count", 40, 0, 100, "");
    u.def("cars.enabled", 1, 0, 1, "开关");
    Tuning w = u;
    w.setOverride("cars.enabled", 1);
    CHECK(u.f("cars.enabled") == w.f("cars.enabled"));
    CHECK(u.hash() != w.hash());  // 覆盖成同样的值也算「带了 --set」，文件头能看出来
}

TEST_CASE("着色器日志：驱动的行号格式改写成 文件:行") {
    const std::string nv = "0(12) : error C1008: undefined variable \"foo\"\n";
    CHECK(gfx::formatShaderLog("shaders/sky.frag", nv) ==
          "shaders/sky.frag:12: error C1008: undefined variable \"foo\"\n");
    const std::string amd = "ERROR: 0:7: 'x' : undeclared identifier\n";
    CHECK(gfx::formatShaderLog("a.frag", amd) == "a.frag:7: ERROR: 'x' : undeclared identifier\n");
    CHECK(gfx::formatShaderLog("a.frag", "其他信息\n") == "其他信息\n");
}
