#pragma once
#include <array>
#include <functional>
#include <memory>

#include <glm/glm.hpp>

#include "box/box_input.h"
#include "box/food.h"
#include "box/sealed_liquid.h"
#include "box/fries.h"
#include "box/soup.h"
#include "box/soup_surface.h"
#include "box/soup_swe.h"
#include "box/splash.h"
#include "box/splash_gl.h"
#include "box/fluid_surface_gl.h"
#include "box/floor_film.h"
#include "box/stain.h"
#include "box/stain_gl.h"
#include "gfx/camera.h"
#include "gfx/framebuffer.h"
#include "gfx/ibl.h"
#include "gfx/postprocess.h"
#include "gfx/mesh.h"
#include "gfx/shader.h"
#include "gfx/shadow.h"
#include "gfx/texture.h"
#include "box/materials.h"

namespace core {
class Metrics;
}

namespace box {

// 箱子尺寸和碗的剖面，单位米（tuning：box.* / bowl.*）。T005 的汤会用同一套碗的剖面。
struct BoxGeometry {
    static constexpr float wallThickness = 0.02f;  // 外景箱壳与箱内监看共用的壁厚（m）
    float innerWidth = 0.40f;   // 箱内宽（x）和深（z）
    float innerHeight = 0.38f;  // 箱内高（y）
    float bowlRadius = 0.08f;   // 碗口内半径 R
    float bowlDepth = 0.055f;   // 碗内深 D：碗内壁是抛物面 y = 碗底 + D·(r/R)²
    float bowlThickness = 0.006f;

    float floorY() const { return -0.5f * innerHeight; }        // 箱底（箱子坐标系，原点在箱子中心）
    float bowlBottomY() const { return floorY() + bowlThickness; }  // 碗内壁最低点
};

// 保温箱内部：接收 BoxInput，画出箱子里面的样子。
//
// 坐标系就是 BoxInput 的箱子坐标系：x 右、y 上、z 后（车头朝 -z），原点在箱子中心。
// 相机固定在这个坐标系里（从车尾上方看进箱口），所以箱子在画面里不动，动的是里面的东西；
// 这正是骑手回头看箱子的感受。
//
// T004：箱壁、碗和一根「等效重力箭头」；T005：碗里的汤（box::Soup，平面汤面 v0）；
// T006：汤 v1（box::SoupSwe，高度场浅水方程）。两个模型同时推进、吃同样的输入，
// 参数 soup.model 决定画哪个、统计哪个（0 = 平面 v0，1 = 浅水 v1），在 F1 面板里可以随时切换对比。
// T007：碗右边的纸盒和 20 根薯条（box::Fries，胶囊刚体 + 序列冲量）。
class BoxScene {
public:
    BoxScene();  // 登记 box.* / bowl.* / boxview.* / soup.* 参数
    ~BoxScene();

    void reset();  // 输入清零、汤复原（R 重开本单）
    // 每个物理步调用一次：记录输入并推进汤（汤内部按 240 Hz 子步）
    void step(const BoxInput& in, double dt);
    const BoxInput& input() const { return m_in; }
    const Soup& soup() const { return m_soup; }          // v0
    const SoupSwe& soupSwe() const { return m_swe; }     // v1
    static bool useShallowWater();                       // 当前选的是不是 v1（soup.model）
    double soupFraction() const;  // 当前模型的汤剩余比例（完好度）0..1
    double soupVolume() const;    // 当前模型的汤体积 m³
    const Fries& fries() const { return m_fries; }
    const Stain& stain() const { return m_stain; }
    const SpillWarning& spillWarning() const { return m_warning; }
    // 预警用的液面离碗沿距离 m：不计碗壁上的薄膜（warn.film_mm）
    double warningGap() const;

    // CSV：soup.volume_ml / soup.fraction / soup.slope_x / soup.slope_z / soup.ripple_mm / soup.rim_gap_mm /
    //      fries.in_count / fries.fraction / fries.ke_mj / fries.awake /
    //      warn.gap_mm / warn.active / warn.level /
    //      stain.volume_ml / stain.wet_area_cm2 / stain.peak_mm / stain.cx_cm / stain.cz_cm /
    //      splash.alive / splash.spawned / splash.air_ml / splash.landed_ml / splash.tray_ml / splash.fallback_ml（T022）
    void registerMetrics(core::Metrics& m);
    void writeMetrics(core::Metrics& m) const;

    // 渲染到内部 FBO（w×h 像素，应与要贴的格子同尺寸），再拷到默认帧缓冲的 (x,y,w,h)
    // 外景回调在右下 HDR 和深度缓冲里绘制道路、车和箱壳，独立箱子场景可不传。
    struct Surroundings {
        glm::vec3 eye;
        // 先画场景和固定壁，再调用 drawContents，最后画透视后壁和活动盖。
        std::function<void(const glm::mat4&, const glm::vec3&, const std::function<void()>& drawContents)> draw;
    };
    void renderTo(int x, int y, int w, int h, double alpha, const Surroundings* scene = nullptr);
    void drawCargo(const glm::mat4& viewProj, const glm::vec3& eye, double alpha);
    static gfx::Camera inspectionCamera(const BoxGeometry& g, glm::vec3 eye, float aspect, float progress,
                                        float orbitDegrees, bool onboard = false);

    // 供打开的车尾箱借用已经上传的内衬贴图，不改变箱内相机和光照。
    bool bindShellFoil(gfx::Shader& shader) const;
    static BoxGeometry readGeometry();
    static BowlShape readBowlShape();
    static SoupParams readSoupParams();
    static FriesParams readFriesParams();
    static FriesLayout readFriesLayout();  // T024：box.layout = 1 时带上薯条桶和三个容器
    static ContainerParams readContainerParams();
    static StainParams readStainParams();
    static FloorFilmParams readFilmParams();      // T025：箱底液膜的流动
    static FloorReliefParams readReliefParams();  // T025：箱底起伏
    static bool flowOn();                         // stain.flow
    const FloorFilm& floorFilm() const { return m_film; }
    static SplashParams readSplashParams();
    SplashWorld splashWorld() const;  // 液滴能碰到的箱壁、碗、纸盒（T022）
    const Splash& splash() const { return m_splash; }
    static SpillWarningParams readWarningParams();

    // ---- T026 一局三单：箱子里装哪几样（box/food.h 的 FoodBits）----
    // 清单在下一次 reset 时生效。默认 kFoodLegacy：汤 + 薯条，三个容器是空的摆设（旧场景、旧回放不变）；
    // 别的清单下，容器跟着餐品走：没有的那样，容器也不在箱子里（box.layout = 0 时只有汤和薯条）
    void setMenu(int items) { m_menu = items; }
    int menu() const { return m_menu; }
    int items() const { return m_items; }  // 现在箱子里还有的
    // 顾客拿走这几样：容器连同「还在容器里」的东西一起拿走；掉在箱底的薯条、煎饺和洒出来的汤留下，碰撞体、液膜的遮挡跟着换
    void removeItems(int items);
    // 某样的完好比例 0..1：固体 = 在容器里的比例，液体 = 剩余比例。已经拿走的返回拿走那一刻的值；从来没有的返回 1
    double itemFraction(int bit) const;
    double leakedVolume() const;  // 可乐、酸辣粉累计漏出 m³
    const Fries& dumplings() const { return m_dumplings; }
    const SealedLiquid& cola() const { return m_cola; }
    const SealedLiquid& tub() const { return m_tubLiquid; }
    // 快照：箱内全部模拟状态（汤、薯条、煎饺、可乐、酸辣粉、液滴、湿痕、液膜、预警、清单）。
    // T026 的 R 重来本单：开单时拍一张，R 时还原（满箱的东西不会凭空回来，前面几单洒的汤还在）
    struct Snapshot;
    std::shared_ptr<const Snapshot> snapshot() const;
    void restore(const Snapshot& s);
    static FriesParams readDumplingParams();
    static SealedLiquidParams readColaParams(const ContainerParams& c);
    static SealedLiquidParams readTubParams(const ContainerParams& c);

    // T027 结算开箱：
    //   1) 光照：骑行时 on=false（保持原光照不变）；盖板显现时短暂遮光，开盖前保持骑行光
    //   2) 视角：zoomT ∈ [0,1] 从监看视角转到骑手一侧，按箱口和箱底自动取景，orbitDeg 可选慢转
    //   3) 泡汤查询（只读，不影响模拟）：判断本单固体（薯条/煎饺）是否有掉出容器并落在箱底湿区上的
    void setSettleLight(bool on, float visibility, float openFactor, bool closing = false);
    static float lidVisibility(float zoom, float open, float fadeFraction);
    static float inspectionLight(float visibility, float closed, float fullyOpen, bool closing);
    float lidOpacity() const { return m_lidVisibility; }
    void setSettleView(float zoomT, float orbitDeg = 0.0f);
    float openFactor() const { return m_openFactor; }
    bool hasSoakedSolid(int items) const;

private:
    FluidSurfaceGL m_fluidSurface;
    void initGL();
    void resetStain();
    void resetFilm();  // T025：按当前的箱子、容器、起伏参数重建箱底液膜网格（清空）
    // T019：画在窗口上（色调映射之后，界面颜色不受曝光影响），(x, y) 是格子在窗口里的左下角
    void drawWarningBorder(int x, int y, int w, int h, double alpha);
    // T019：箱内灯光（tuning boxview.light_*，线性；T021 起主光 + 补光）设到着色器上；三个着色器共用
    void setBoxLights(gfx::Shader& sh, const glm::vec3& eye) const;
    glm::vec3 effectiveLightDir() const;  // T027：结算开盖时主光方向从开口一侧扫进箱内
    float effectiveLightMul() const;      // T027：骑行时为 1.0；结算时先暗再亮
    // T021：不透明的实体（箱壁、碗、纸盒、薯条），主 pass 和阴影 pass 共用；阴影 pass 里可选多画一面后壁
    void drawSolids(const BoxGeometry& g, double alpha, bool shadowPass, bool walls = true);
    void drawInterior(const glm::mat4& viewProj, const glm::vec3& eye, double alpha, bool external, bool walls, int w, int h);
    // T021：箱内主光的阴影图（正交投影罩住整个箱子），画完设好 m_shadowU
    void renderShadowMap(const BoxGeometry& g, double alpha);
    // T020（D081）：箱内环境图（箱口亮、箱壁暗）和它的 IBL；参数变了才重烘。会换帧缓冲，在绑定 HDR 画布之前调用
    void updateEnv(const BoxGeometry& g);

    BoxInput m_in;
    bool m_settleLightOn = false;     // T027：是否启用结算光照覆盖（false = 骑行原光照 1.0）
    float m_lidVisibility = 0.0f;     // 观察窗中盖板的显现程度，与物理开度分开
    bool m_closing = false;
    float m_openFactor = 0.0f;        // T027：开箱开合程度 k ∈ [0,1]（0 合上，1 全开）
    float m_settleZoom = 0.0f;        // T027：放大视角插值 ∈ [0,1]
    float m_settleOrbitDeg = 0.0f;    // T027：展示时绕竖轴缓慢旋转角度（度）
    glm::vec3 m_geffPrev{0.0f, -9.81f, 0.0f}, m_geffCurr{0.0f, -9.81f, 0.0f};  // 渲染插值用
    Soup m_soup;
    Soup::State m_soupPrev;  // 渲染插值用
    SoupSwe m_swe;
    std::vector<double> m_swePrev;  // 上一步的水深（渲染插值用）
    int m_sweGridN = 0;             // m_swe 是按多大的网格建的（soup.grid_n 变了就重建）
    Fries m_fries;
    Fries m_dumplings;          // T026：盘子上的煎饺（和薯条同一个求解器，换成盘子当托盘；两者互相穿过，D097）
    SealedLiquid m_cola, m_tubLiquid;  // T026：有盖的可乐、酸辣粉
    int m_menu = kFoodLegacy;   // T026：下次 reset 装哪几样
    int m_items = kFoodLegacy;  // 现在还有哪几样
    int m_containers = kFoodAll;  // 箱子里还在的容器（旧清单：全部，当摆设）
    std::array<double, 5> m_removedFraction{1, 1, 1, 1, 1};  // 拿走那一刻的完好比例（按位的下标）
    FriesLayout layoutFor(bool dumplings) const;  // 按还在的容器建碰撞体
    std::function<bool(double, double)> filmSolid() const;  // 箱底被挡住的地方（碗脚、还在的容器）
    double liveFraction(int bit) const;
    Stain m_stain;
    FloorFilm m_film;  // T025：箱底液膜的流动（stain.flow = 1 时才用）
    double m_filmUs = 0.0, m_filmUsMax = 0.0;  // 流动模拟的耗时（微秒，只打日志）
    long long m_filmSteps = 0, m_filmSubsteps = 0;
    SpillWarning m_warning;
    Splash m_splash;     // T022：飞溅的液滴
    SplashGL m_splashGL;
    double m_splashUs = 0.0, m_splashUsMax = 0.0;  // 液滴模拟的耗时（微秒，只用来打日志，不进模拟）
    long long m_splashSteps = 0;
    struct Cols {
        int volume = -1, fraction = -1, slopeX = -1, slopeZ = -1, ripple = -1, rimGap = -1;
        int friesIn = -1, friesFraction = -1, friesKe = -1, friesAwake = -1;
        int warnGap = -1, warnActive = -1, warnLevel = -1;
        int stainVolume = -1, stainArea = -1, stainPeak = -1, stainCx = -1, stainCz = -1;
        int stainMobile = -1, stainSpeed = -1, stainSub = -1, stainMaxU = -1;  // T025：只在 stain.flow = 1 时登记
        int splashAlive = -1, splashSpawned = -1, splashAir = -1, splashLanded = -1, splashTray = -1, splashFallback = -1;
        int foodCola = -1, foodDumpling = -1, foodTub = -1, foodLeak = -1;  // T026：只在清单里有新餐品时登记
    } m_cols;

    bool m_glTried = false;
    gfx::Shader m_lambert, m_soupShader, m_floorShader, m_borderShader;
    StainGL m_stainGL;
    unsigned m_emptyVao = 0;  // 全屏三角形用（顶点由 gl_VertexID 算出来）
    SoupSurfaceGL m_soupMesh;
    std::vector<SoupVertex> m_soupVerts;  // 每帧重算的汤面顶点（留着内存反复用）
    gfx::Mesh m_cube, m_bowl, m_disc, m_capsule;
    std::array<double, 6> m_fryMeshKey{};  // 薯条网格按哪组尺寸、形状生成的（半径、半长、形状、边长比、圆角比、端头比）
    BoxGeometry m_bowlBuiltFor;  // 碗的网格按哪组参数生成的（参数变了就重建）
    gfx::PostProcess m_post;  // T019：HDR 画布 + 色调映射（取代原来的 8 位 FBO + blit）
    gfx::ShadowMap m_shadowMap;   // T021：箱内主光的阴影图（补光不投影子）
    gfx::ShadowUniforms m_shadowU;  // 这一帧主 pass 采样阴影图的参数
    gfx::Shader m_envShader;        // T020：shaders/ibl/box_env.frag
    gfx::CubeMap m_envSrc;          // T020：箱内环境图（IBL 的源图）
    gfx::Ibl m_ibl;                 // T020：从它预计算的辐照度图、预滤波图、BRDF LUT
    gfx::IblUniforms m_iblU;
    std::array<float, 8> m_envKey{};  // 上次烘焙时的参数（变了才重烘）
    unsigned m_envProgram = 0;        // 上次烘焙时 box_env 的程序号（热重载后会变）
    gfx::Camera m_camera;

    // ---- T023：箱内材质 ----
    enum MatKind { kFoil = 0, kPorcelain, kPaper, kFries, kMatCount };
    struct MatTextures {
        gfx::Texture2D albedo, normal, rough;
        bool valid() const { return normal.valid() && rough.valid(); }
    };
    gfx::Shader m_matShader;                       // shaders/box_mat.*
    std::array<MatTextures, kMatCount> m_procTex;  // 程序化贴图（box::materials）
    std::array<MatTextures, kMatCount> m_cc0Tex;   // CC0 素材（assets/textures/）；读不到的那项无效，退回程序化
    gfx::Texture2D m_white;                        // 1×1 白：没有颜色图的材质（铝箔）用
    int m_foilSetLoaded = -1;                      // 已加载的是哪一套 CC0 铝箔（boxmat.foil_set）
    bool m_cc0Loaded = false;                      // 瓷、纸的 CC0 素材读过没有（第一次切到 boxmat.source = 1 时才读）
    void initMaterials();
    // 程序化铝箔按当前 tuning 生成；参数（样式、保温袋铝膜的各项、foil_tile、foil_normal）变了才重新生成，F1 调参即时生效
    void updateProcFoil();
    materials::BagFoilParams m_foilParams;  // 当前的程序化铝箔是按哪组参数生成的
    int m_foilStyleBuilt = -1;
    float m_foilStrengthBuilt = -1.0f;
    void loadCc0(MatKind kind, const std::string& name);  // 读 assets/textures/<name>/ 的三张图
    bool matOn() const;  // boxmat.enabled 且着色器、贴图都就绪
    gfx::Shader& solidShader() { return matOn() ? m_matShader : m_lambert; }
    // ---- T024：箱内容器（薯条桶、可乐杯、塑料盒、盘子）的网格。参数在复位时定下来，变了才重建 ----
    ContainerParams m_cont, m_contBuilt;
    bool m_contValid = false;
    gfx::Mesh m_bucketMesh, m_cupBody, m_cupLid, m_straw, m_tubBody, m_tubLid, m_plateMesh;
    gfx::Mesh m_dumplingMesh;  // T026 修订：月牙形煎饺（平底 + 饱满肚身 + 顶部捏合褶边，本体 +z 朝下贴底）
    std::array<double, 4> m_dumplingKey{};
    void updateContainerMeshes();
    void drawContainers(gfx::Shader& sh, bool mat);
    // 绑定一种材质的贴图（单元 1–3）并设好它的参数（uMaterial、uColor、uTile……）
    void bindMaterial(gfx::Shader& sh, MatKind kind) const;
};

// T024 修订：方条薯条（圆角长方体，长轴 +y；半边长 halfSide、圆角半径 corner、半长 halfLen）。纯 CPU，可单元测试。
void fryMeshData(float halfSide, float corner, float halfLen, int cornerSegs, std::vector<gfx::Vertex>& v,
                 std::vector<uint32_t>& idx);

// T026 修订：月牙形煎饺网格（长轴 +y，本体 +z 朝下贴在 z = +radius，顶部 -z 捏合褶边脊）。纯 CPU，可单元测试。
void dumplingMeshData(float radius, float halfLen, float widthScale, float flatScale, std::vector<gfx::Vertex>& v,
                      std::vector<uint32_t>& idx);

// 碗的网格（抛物面旋转体：内壁 + 外壁 + 碗沿），法线解析计算。纯 CPU，可单元测试。
void bowlMeshData(const BoxGeometry& g, int segments, int rings, std::vector<gfx::Vertex>& v,
                  std::vector<uint32_t>& idx);

}  // namespace box
