# 技术方案

> 需求见 `design.md`，本文件只回答“怎么做”。已定的方案要修改，需人确认并在 `decisions.md` 记一条。
> 状态标记：【定】已拍板 ·【暂】默认方案，可以随实现调整 ·【备】备选

## 1. 技术栈【定】

| 方面 | 选型 |
|---|---|
| 语言 | C++20，MSVC（VS 2026 / v145） |
| 图形 API | OpenGL 4.5 Core，DSA 风格，开启 debug output |
| 构建 | CMake ≥ 3.25，第三方库源码放在 `third_party/` |
| 窗口/上下文 | GLFW 3.4（各库的具体版本和来源见 `third_party/*/VERSION.txt`） |
| GL 加载 | glad2（gl 4.5 core + KHR_debug，header-only，由 gen.glad.sh 生成） |
| 数学 | GLM 1.0.3 |
| UI / HUD / 调参面板 | Dear ImGui v1.92.9b（master 分支，用不到 docking）；中文字体在运行时从 `C:/Windows/Fonts` 加载（依次尝试 msyh → NotoSansSC → simhei） |
| 图像 | stb_image、stb_image_write |
| JSON | nlohmann/json（用于 tuning.json、回放文件头） |
| 单元测试 | doctest |
| 音频（加分项） | miniaudio |
| 物理 / 流体 | **全部手写，不用库** |

## 2. 总体架构

```
 ┌──────────── ride（城市侧）────────────┐          ┌──────── box（箱内）────────┐
 │ City(网格/道路/事件)  Traffic(车流/灯)  │          │ Soup(浅水方程)              │
 │        └──→ Vehicle(运动学自行车模型) ──┼─BoxInput─→│ Fries(刚体)  Stain(湿痕)    │
 └──────────────────────────────────────┘          └──────────┬────────────────┘
                     game：Order / Timer / Scoring ←── 完好度 ──┘
```

- **单向耦合**：箱子只接收 `BoxInput`，不反向影响车（design.md「保温箱系统」）。
- `BoxInput`（箱子坐标系）：
  ```cpp
  struct BoxInput {
      glm::vec3 linAccel;   // 箱体原点的线加速度 (m/s²)，不含重力
      glm::vec3 angVel;     // 角速度 (rad/s)
      glm::vec3 angAccel;   // 角加速度 (rad/s²)
      glm::quat tilt;       // 箱体相对世界竖直方向的姿态（车身倾斜、俯仰）
      float     impulse;    // 本步的碰撞冲击强度（0 表示无）
  };
  ```
- 箱内所有模拟都在箱子坐标系里用**等效重力** `g_eff = R⁻¹·g − a_box` 计算（非惯性系）。转弯时的离心项由 `linAccel` 的横向分量体现。
- `BoxInput` 可以有三个来源：Vehicle、键盘直驱（box_test 场景）、回放脚本。这样 W1–W2 打磨箱子时不需要城市。

## 3. 运行时基础设施【定】

- **主循环**：物理固定 120 Hz，渲染按 vsync，渲染时插值；箱内用 2 个子步（240 Hz）。
- **确定性 + 回放**：每一物理步记录输入（油门、刹车、转向、按键事件）；`--replay` 回放时结果逐帧一致（同一机器、同一编译配置下）。
- **命令行参数**（模型自测用，T002a 已实现，完整列表见 `--help`）：`--scene` `--steps N`（按物理步计数退出，确定性对比用它）`--frames N` `--replay` `--record` `--log <csv>`（每步一行，`%.9g`）`--screenshot <png>` `--hidden`（不可见窗口；NVIDIA 下能直接读回后缓冲，不需要 FBO）`--fps-cap N` `--fast`（每帧固定 2 步）`--root` `--gl-selftest`。
- **回放格式**：文本，JSON 头 + `步号 按键…`（只记变化）+ `END`；pressed 不存，由 `InputTracker` 从 down 的变化推出。实测 Debug 和 Release 的结果逐字节一致。
- **热重载**（T002b 已实现）：`shaders/` 和 `config/tuning.json` 每 0.5 秒检查修改时间，实测保存后约 0.1–0.5 s 生效；着色器编译失败时保留旧版本；tuning 坏 JSON 时保留旧值。F1 面板（double 滑条和取色器）保存时把改过的项标记为 `_owner: human`。tuning 的哈希写进回放文件头。
- **场景**：`sandbox`（测试夹具：键盘推着走的小球，D009）、`box_test`（只有箱子，键盘直接产生 BoxInput）、`ride_flat`（平地 + 方块车）、`city`、`game`（完整一局）。

## 4. 箱内

### 4.1 汤【暂】
- **v0（W1）**：汤面是一个平面，法线跟随 g_eff，用阻尼弹簧追赶；平面越过碗沿就按超出部分扣体积。
- **v1（W2）**：在碗口外接正方形上建 64×64 的高度场，用碗的圆形做掩码，**虚拟管道法浅水方程**（Mei et al. 2007）：
  - 地形 = 碗底剖面（解析的球冠或抛物面），水深 h，四方向管道流量 f；
  - 驱动力 = g_eff 的水平分量（以“倾斜重力”的形式加到管道压差上），竖直分量调节波速；
  - 越过碗沿的格子向外的流量计为溢出体积，同时生成湿痕 splat；
  - 体积守恒，所以 **完好度 = 当前体积 / 初始体积**；
  - CPU 单线程计算，64² × 240 Hz 的开销很小。
- **葱花/油花**：200–400 个粒子，被高度场的速度场平流，贴在汤面上渲染。
- **着色**：Fresnel 反射（环境 cubemap）+ 屏幕空间折射（先渲染碗内壁，再按法线偏移采样）+ Beer–Lambert 按深度变色（深度 = 汤面高度 − 碗底高度）。
- 【备】GPU compute 版本：只有画面需要更高分辨率时才做。

### 4.2 薯条【暂】
- 20 根胶囊刚体（约 8 × 0.8 cm），完整的刚体状态（位置、四元数、线速度、角速度、惯性张量）。
- 碰撞：胶囊对平面（箱底、纸盒内壁、箱壁）、胶囊对胶囊、胶囊对碗（简化为圆柱外壁）。
- 求解：序列冲量（Sequential Impulse），8 次迭代，带摩擦和恢复系数；有休眠机制。
- 判定：质心离开纸盒 OBB 记为“掉出”；接触到汤面高度场记为“泡汤”，之后受浮力和阻尼，漂在汤面上。
- 【备】如果 W2 稳定性不够：改成 PBD 的“双球 + 距离约束”。

### 4.3 湿痕【暂】
- 箱底 512² 的 R16F 累积纹理（FBO），溢出时按位置和流向 splat 高斯斑点，只增不减。
- 箱底着色器：湿度越高，albedo 越暗、粗糙度越低，并带一点汤的颜色。

### 4.4 箱子视口【定】
- 箱内场景用独立的相机渲染到 FBO，再作为 HUD 贴图合成到右下角（占屏宽约 1/4）。按住 Tab 平滑放大到半屏。
- 溢出预警：汤面最高点到碗沿的距离小于阈值时，边框变红（阈值写在 tuning.json）。

## 5. 骑行与城市【暂】

- **车辆**：运动学自行车模型；油门 0.6 秒内渐变到满；轻刹、急刹是两档减速度；倾角 ≈ atan(v²κ/g) 再低通平滑；转向灵敏度随车速下降。
- **悬挂**：路面高度函数 `roadHeight(x, z)`（减速带、坑洼、马路牙子）驱动一个一维弹簧阻尼，产生竖直加速度，送进 BoxInput。
- **碰撞**：只在 XZ 平面上做，车是 OBB，楼房是 AABB，汽车是 OBB。碰撞后车速归零，产生冲击事件，锁定 3 秒。
- **城市生成**：6×6 街区，带随机种子；道路、路口、红绿灯、事件点都由生成器按表格放置。
- **交通**：车道是网格上的有向线段；汽车沿车道匀速行驶，在停止线前检查红灯和前车距离；路口只走直行和固定转向，不做寻路。
- **导航**：每单预先算好路线（网格上的 BFS），箭头指向下一个路口。

## 6. 渲染【暂】

- **PBR**：Cook-Torrance（GGX + Smith + Schlick），金属度-粗糙度工作流；IBL 启动时预计算（辐照度图、预滤波环境图、BRDF LUT）。
- **阴影**：城市用一张方向光阴影图（4096²，正交投影跟随玩家，带 PCF）；箱内用一盏灯配独立的阴影图。
- **实例化**：楼房、车辆、路灯、树各用一个 draw call；楼房外观由每个实例的参数（尺寸、颜色、随机种子）决定。
- **程序化窗户**：在片元着色器里根据 UV 和种子生成窗格、亮灯和窗框，不用贴图。
- **天空盒**：程序化天空（Preetham 或简化的渐变 + 太阳），烘焙成 cubemap，同时供 IBL 使用。
- **后处理（加分项）**：HDR → 泛光 → ACES 色调映射。

## 7. 代码组织【定】

```
CMakeLists.txt
src/
  core/   app.cpp  window  input  time(固定步长)  replay  cli  log  tuning(热重载)
  gfx/    shader(热重载)  mesh  texture  framebuffer  camera  renderer  shadow  ibl  instancing
  box/    box_input.h  soup  fries  stain  box_scene
  ride/   vehicle  city_gen  traffic  road_events  nav
  game/   order  scoring  comments  session(状态机：接单/骑行/送达/结算)
  ui/     hud  settlement  debug_panels
  main.cpp
shaders/   *.vert *.frag *.comp（按模块分子目录）
config/    tuning.json  comments.json（顾客评语）
tests/     unit/（doctest）  replays/（回放脚本）
assets/    fonts/  （尽量不放模型）
third_party/  glfw glad glm imgui stb nlohmann doctest
docs/
out/       自测产物（截图、CSV），不进 git
```

## 8. 自测与验证【定】

| 验证对象 | 手段 |
|---|---|
| 编译和稳定性 | `--frames 600 --hidden`，返回码为 0，日志里没有 GL error |
| 画面 | `--screenshot`，模型打开图片检查；重要截图存进 devlog |
| 物理数值 | `--replay` + `--log`，检查曲线（例如“急刹回放：汤量损失在 X–Y 之间”） |
| 纯逻辑 | doctest 单元测试（计分、星级、计时、红绿灯周期） |
| 手感 | 🎮 人试玩，调参面板调节，结果写回 tuning.json |
