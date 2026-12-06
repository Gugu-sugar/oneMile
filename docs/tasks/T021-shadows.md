# T021 实时阴影（城市方向光 + 箱内）

| 项 | 值 |
|---|---|
| 状态 | 完成（12/6 人验收通过） |
| 周 | W4（design 里程碑：「有阴影和湿痕」） |
| 依赖 | T019（PBR、HDR 画布、着色器 `#include`）、T010（实例化 + 视锥剔除）、T016–T018（车流、杂物、骑手群的渲染器）、T004（箱子画面） |
| 需先审计划 | 否（tech-spec §6 已定方案：城市一张 4096² 方向光阴影图，正交投影跟随玩家，带 PCF；箱内一盏灯配独立的阴影图。人 12/5 在聊天里说「接下来做阴影」） |
| 预估 | 中（约 1 天：阴影图模块和着色器 0.3 天；城市的阴影 pass 接入各渲染器 0.3 天；箱内 0.2 天；检查、文档、学习报告 0.3 天） |
| 对应需求 | design.md「技术点」表：实时阴影（城市里的楼房和车辆，箱内的餐品）必做；里程碑 W4「有阴影和湿痕」 |
| 相关决定与发现 | D012（画面风格）、D077 / D078（T019 线性工作流；「阴影做完后再一起看对比」）、D040（LOD、剔除必做） |

> 编号说明：T020 已预留给 IBL + 天空盒（Q50、D077），阴影先做，所以是 T021。

## 目标

1. **城市**：太阳（方向光）投下楼房、汽车、骑手群、杂物、灯杆和玩家自己的影子，落在路面、人行道、楼和车上。
2. **箱内**：箱口上方那盏灯投下碗、纸盒、薯条（和箱壁）的影子，落在箱底、碗、薯条和汤面上。
3. 阴影只挡**太阳直射**那一项，环境光不变（物理上影子里仍有天光）。

## 范围

- 范围内：
  - `src/gfx/shadow.{h,cpp}`（新）：阴影图（深度纹理 + 只有深度的 FBO，硬件比较 + 线性过滤）；方向光的正交 light-space 矩阵（纯函数，带「按纹素对齐」防抖，可单元测试）
  - `shaders/common/shadow.glsl`（新）：`sunShadow()`：法线偏移 + 深度偏移 + 3×3 PCF + 边缘淡出；`uShadowPass` 让片元着色器在阴影 pass 里直接返回
  - `shaders/common/pbr.glsl`：`shadePbr` 多一个参数「太阳可见度」，只乘直射项
  - 接收阴影的着色器：`instanced.frag`、`lambert.frag`、`ground.frag`、`box_floor.frag`、`soup.frag`（只乘太阳那两项：漫反射和高光）
  - `src/gfx/postprocess.{h,cpp}`：加 `rebind()`（阴影 pass 换了帧缓冲，回到 HDR 画布不清屏）
  - `src/game/scenes/ride_flat.{h,cpp}`：`ViewFrame` 加 `shadowPass`、`cullViewProj`；`drawRide` 先画阴影 pass（同一套 `drawWorld` + 玩家），再画主 pass；`applyFrameUniforms` 设阴影 uniform、绑定阴影图
  - `src/game/scenes/city.cpp`、`delivery.cpp`：剔除改用 `cullViewProj`；阴影 pass 里不画调试叠加层、光圈、光柱，统计只在主 pass 里记（LOD 换档次数两 pass 相加）
  - `src/box/box_scene.{h,cpp}`：箱内阴影 pass（箱壁、碗、纸盒、薯条），主 pass 接收
  - tuning：`shadow.*`（开关、分辨率、范围、偏移、PCF 半径）、`boxview.shadow_*`
  - 单元测试：`tests/unit/test_shadow.cpp`（中心投到图中心、范围内的点都在图里、纹素对齐）
  - 文档：`docs/algorithms/shadow-mapping.md`（新）、tech-spec §6、学习报告
- 范围外：
  - 级联阴影（CSM）、软阴影（PCSS）、点光源 / 聚光灯阴影
  - 环境光遮蔽（AO）
  - `sandbox` 场景（T002 的测试台，不是骑行场景）
  - 汤作为投影物（半透明，不进阴影图）；汤的着色模型（「液体着色」卡）
  - 不改任何模拟代码：CSV 必须和改前逐字节相同

## 验收标准

- [x] A1 Debug、Release 编译 0 警告；单元测试全部通过（含新增的阴影矩阵测试）
- [x] A2 全部回放（7 种场景）都能跑，0 条 `[GL ERROR]`、0 条 `[SHADER ERROR]`
- [x] A3 模拟不受影响：全部回放的 CSV 和改前逐字节相同
- [x] A4 城市里看得到楼房、汽车、骑手、杂物、灯杆、玩家投在地面和别的物体上的影子；楼房受光面没有条纹（shadow acne），影子和物体接地处没有明显脱开（peter panning）（截图）
- [x] A5 相机移动时影子边缘不闪（纹素对齐：单元测试 + 连续两帧截图对比）；阴影范围边缘是渐隐的，不是一条硬线（截图）
- [x] A6 箱内：碗、纸盒、薯条在箱底投影；碗沿 / 薯条的影子落在汤面上（截图）
- [x] A7 性能：Release `delivery` 帧时间增加 ≤ 1.5 ms（和改前交替量 3 轮）
- [x] A8 F1 能关掉阴影（`shadow.enabled` = 0）且画面和改前一致；能调范围、偏移、PCF 半径 🎮 影子深浅、软硬由人拍板

## 人工备注

（人写）

---
## 模型理解

### 1. 复述目标

design.md 技术点「实时阴影」必做，W4 里程碑要求「有阴影」。T019 之后人觉得画面「平」，D078 约定阴影做完再一起看对比——影子是明暗对比的主要来源。方案按 tech-spec §6（已定）：两遍渲染的 **shadow mapping**。第一遍站在太阳的位置、只画深度，得到「从太阳看过去，每个方向上最近的东西有多远」；第二遍正常画，每个像素换算到太阳的视角，比一比自己是不是比记录的更远——更远就说明中间有东西挡着，在影子里。

### 2. 实现计划

① **`gfx::ShadowMap`**（`src/gfx/shadow.{h,cpp}`）：`DEPTH_COMPONENT32F` 纹理，`GL_COMPARE_REF_TO_TEXTURE` + `GL_LINEAR`（硬件一次比较 2×2 个纹素再双线性混合，免费的 PCF），`CLAMP_TO_BORDER` 边框深度 1（图外 = 受光）。`begin()` 绑定、设视口、清深度；不挂颜色附件（`glDrawBuffer(GL_NONE)`）。

② **light-space 矩阵**（纯函数 `gfx::directionalShadow(lightDir, center, radius, mapSize, depthBack, depthFront)`）：光的观察矩阵只取旋转（看向 −lightDir）；把中心点变到光空间，x、y **按纹素大小取整**再搭正交投影 ±radius。这样相机怎么动，世界里的一个点总是落在同一个纹素的同一个位置，影子边缘不闪。深度范围往太阳方向多留 `depthBack`（远处高楼的影子也要进来）。

③ **着色器**：`common/shadow.glsl` 的 `sunShadow(worldPos, N, L)`：沿法线把采样点往外推 `normal_offset` 个纹素（越斜推得越多），再减一个很小的深度偏移，3×3 次硬件比较取平均（PCF），离阴影图边缘最后 10% 渐隐成「无阴影」。`shadePbr` 加第 6 个参数 `sunVis`，只乘直射项。各 `main()` 开头 `if (uShadowPass > 0.5) return;`：阴影 pass 只要深度，跳过整个 PBR。

④ **城市的阴影 pass**（`RideFlatScene::drawRide`）：算完相机和光照后，以玩家前方 `shadow.ahead × radius` 处为中心算 light 矩阵；`m_frame.viewProj = m_frame.cullViewProj = light 矩阵`、`shadowPass = true`，调用同一个 `drawWorld()` 和玩家骑手，然后恢复、`m_post.rebind()`，再画主 pass。地面块不画进阴影图（它们只接收；路缘 15 cm 的影子可以忽略，还顺带免掉了最大一片面积的自阴影条纹）。剔除改用 `cullViewProj`：阴影 pass 按光的正交视锥剔除，相机背后的高楼照样投影进画面。

⑤ **渲染器的状态**：车流、骑手群的 LOD 在第一遍（阴影 pass）里就按骑行相机的距离选好档；第二遍距离相同，档位不变，所以两遍画的是同一个档。骑手的扭头低通在第二遍里 dt = 0，姿势也相同。LOD 统计：「可见数、三角形数」只在主 pass 里记；「换档次数」两遍相加（换档只会发生在其中一遍）。

⑥ **箱内**：同样的流程，独立的 2048² 阴影图，正交投影覆盖整个箱子，光方向就是现在的 `(0.3, 1, 0.5)`。投影物：箱壁（含半透明的后壁，物理上它是不透明的保温层）、碗、纸盒、薯条；接收：以上全部 + 箱底 + 汤面。

⑦ **tuning**：`shadow.enabled`、`shadow.size`（1024–8192，默认 4096）、`shadow.radius`（m，默认 90）、`shadow.ahead`、`shadow.normal_offset`（纹素）、`shadow.bias`（cm）、`shadow.pcf`（纹素）；`boxview.shadow_enabled`、`boxview.shadow_normal_offset`、`boxview.shadow_bias`。

⑧ **文档**：`docs/algorithms/shadow-mapping.md`；tech-spec §6 补实现细节；学习报告从「深度缓冲 = 课上的 Z-buffer」讲起。

### 3. 风险与不确定点（括号里是默认假设）

1. **影子有多黑**：现在环境光倍数 2.0（D078），影子里只剩环境光，会是偏蓝的灰。（默认：物理上就该这样，不加「阴影浓度」这种非物理参数；截图给人看，太浅就由人降环境光。）
2. **箱内后壁的影子**：灯从后上方照进来，后壁（靠相机、半透明那面）会在近处的箱底投一条影子。（默认：投——它物理上是不透明的保温层；画面上如果挡住了碗再说。）
3. **两遍上传实例缓冲**：同一个缓冲一帧里 `SubData` 两次，驱动可能等 GPU。（默认：先量帧时间；超标再改成每帧换缓冲。）
4. **阴影 pass 的开销**：4096² 的深度图，城市几百个实例。（默认：片元着色器在阴影 pass 里直接返回，应该在 1 ms 左右。）
5. **低太阳**：`light.elevation` 最低 5°，影子会拉得很长，深度范围按 `radius / tan(高度角)` 自动放大。

### 4. 自测方案

| 验收 | 怎么验证 |
|---|---|
| A1 | Debug / Release 编译看警告；`ctest` |
| A2、A3 | `out/t021/regress.sh`：改前 exe（`--root out/t021/before_root`）和改后 exe 各跑全部回放，日志 grep 错误，CSV 逐个 `cmp` |
| A4 | `delivery_full`、`city_car_hit`、`city_swarm_hit` 截图，Read 打开看楼、车、骑手、灯杆的影子；近看楼房受光面 |
| A5 | 单元测试纹素对齐；同一回放第 N、N+1 步截图对比影子边缘；俯视图（F2）看阴影范围的边 |
| A6 | `box_test`（`fries_rest`）和 `delivery` 的箱子格截图 |
| A7 | Release `delivery_full --fps-cap 0` 计时，改前改后交替 3 轮 |
| A8 | `--set shadow.enabled=0` 截图和改前 exe 同帧截图做像素差 |

## 实施记录

12/5 一天做完，按计划 ①–⑧ 的顺序。人在聊天里说「接下来做阴影」，卡片没走草稿审批（方案 tech-spec §6 已定，见头部说明）。

- **① ② 阴影图模块**（新，`src/gfx/shadow.{h,cpp}`）：`directionalShadow`（只取旋转的 lookAt → 中心按纹素取整 → `glm::ortho`）、`ShadowMap`（`DEPTH_COMPONENT32F`、比较模式 + 线性过滤、边框深度 1、只有深度附件的 FBO）、`setShadowUniforms`、`bindShadowTexture`。
- **③ 着色器**：新 `shaders/common/shadow.glsl`（`sunShadow`：法线偏移 + 深度偏移 + 3×3 硬件 PCF + 最外 10% 渐隐）。`shadePbr` 加第 6 个参数 `sunVis`，只乘直射项。`instanced.frag`、`lambert.frag`、`ground.frag`、`box_floor.frag` 接收阴影，`main()` 开头 `uShadowPass` 直接返回；`soup.frag` 只让灯直射的漫反射和高光乘可见度。
- **④ 城市**：`ViewFrame` 加 `shadowPass`、`cullViewProj`、`shadow`；`drawRide` 拆出 `renderShadowMap` 和 `drawPlayer`；阴影 pass 调用同一个 `drawWorld()` + `drawPlayer()`，不画地面；`PostProcess` 加 `rebind()`。
- **⑤ 渲染器状态**：`city.cpp` 剔除全部改用 `cullViewProj`；阴影 pass 里不画调试叠加层、不记统计，LOD 换档次数两遍相加。`delivery.cpp` 阴影 pass 里不画光圈和光柱。车流、骑手群、杂物的渲染器**没改**。
- **⑥ 箱内**：`BoxScene` 拆出 `drawSolids`（左右前三面箱壁、碗、纸盒、薯条，主 pass 和阴影 pass 共用）和 `renderShadowMap`；主 pass 的三个着色器在 `setBoxLights` 里拿到阴影参数。
- **⑦ tuning**：`shadow.*` 8 项、`boxview.shadow_*` 6 项、`boxview.light_x / light_z`（以前写死的灯方向 (0.3, 1, 0.5) 挪进 tuning，默认不变）。
- **⑧ 文档**：`docs/algorithms/shadow-mapping.md`、tech-spec §6、CLAUDE.md 着色器一条、学习报告 L023。
- **和计划不一样的地方**：
  - **箱内后壁默认不投影**（计划默认是投）：灯在后上方，后壁的影子盖住了靠近相机的半个箱子和整盒薯条（`out/t021/box_cmp1.png` 右）。它是剖开给人看的那面（半透明），所以默认不投，加开关 `boxview.shadow_back_wall`。
  - **箱内灯的方向挪进 tuning**（计划外）：默认方向下纸盒和薯条在右壁的影子里，看不到薯条自己的影子。没改默认值，拍了 4 种方向的对比给人选（见检查记录 A6）。
  - **占位深度纹理**：阴影 pass 里先把单元 5 解绑成 0，NVIDIA 每次绘制都报 `id=131222`「shadow sampler 用了非深度纹理，未定义行为」，改成绑一张 1×1 的占位深度纹理。
  - **单元测试写错一次**：以为正交方块 ±R 在地面上也盖住 ±R 的方块，四个角出界；改成检查半径 0.9R 的圆盘（方块投到斜地面是平行四边形，保证的是圆盘）。
- **默认参数**：`shadow.radius` 90 m（纹素 4.4 cm），中心在玩家前方 45 m（身后 45 m、前方 135 m），`normal_offset` 1.5 纹素，`bias` 2 cm，`pcf` 1 纹素；箱内 2048²（纹素约 0.4 mm）。
- **顺带**：`post.emissive` 的 json 说明被程序按 T019 的代码自动同步（值没变）。

**12/6 第二轮（人看完第一轮的反馈）**
- **人手调了城市**（D079）：`light.azimuth` 219.922、`light.elevation` 60.564、`shadow.size` 5980.638、`shadow.radius` 68.794、`shadow.ahead` 0.502、`shadow.depth_extra` 252.918、`shadow.pcf` 0.949，tuning 里已标 `_owner` human。把这几个值原样写成代码默认值（`ride_flat.cpp:56–57`、`:75–82`），json 没动。人的观察：「radius 拉到最低影子质量最高，但远处影子就没了；调这个比调像素还有用」。
- **箱内灯光：先做错一版**。人说「一左一右两个灯比较好看，稍微牺牲一点点性能」，我理解成两盏都投影子，给第二盏灯加了第二张阴影图（纹理单元 6）。截图上每个东西两道影子，人纠正：「两盏灯应该是补光效果，而不是叠两层阴影」。第二张阴影图整个撤掉（`gfx/shadow.*` 回到第一轮的样子）。
- **改成主光 + 补光**（D080）：
  - 主光 `boxview.light_x/z/sun` = (−0.3, 0.5)、2.8：换到左后上方（第一轮推荐的方向），投影子，强度不变；
  - 补光 `boxview.fill_x/z/sun` = (0.3, 0.5)、0.8：在右后上方（就是 T019 那盏灯的位置），**不投影子**。`fill_sun` = 0 就回到只有一盏灯。
  - 着色器：`pbr.glsl` 把一盏直射光的 Cook-Torrance 抽成 `directPbr`，`shadePbr` 的太阳项调它，新加 `fillPbr`（不乘可见度）；`lambert.frag`、`box_floor.frag` 在 `hasFill()` 时加上补光；`soup.frag` 自己的模型里补光的漫反射和高光各加一项。城市里没设 `uFillColor`（恒为 0），这一项整个跳过。
  - 补光强度 0.8 是我按「主补比约 3.5 : 1」给的默认值，待人看。

## 检查记录

改前基线：改前的 Release exe（`out/t021/delivery_before.exe`）+ `--root out/t021/before_root`（`git archive HEAD` 的 shaders 和 config）。回归脚本 `out/t021/regress.sh`（每条回放的 `--scene` 和 `--set` 按 `tests/replays/README.md`）。

| 验收 | 结果 | 证据 |
|---|---|---|
| A1 | ✅ | Debug、Release 全量编译 0 警告；单元测试 214/214（新增 4 个：中心和覆盖范围、同一条光线上的点 (u, v) 相同且深度差 = 距离 / 深度范围、纹素对齐（中心挪 0.003–13.9 m，纹素坐标只差整数）、太阳在正上方不退化） |
| A2 | ✅ | 45 条回放覆盖 7 种场景，全部退出码 0；日志 0 条 `[GL ERROR]` / `[SHADER ERROR]` / `[GL WARN]`（`out/t021/after/*.log`） |
| A3 | ✅ | 45 条 CSV 和改前逐字节相同（`out/t021/base/` vs `out/t021/after/`） |
| A4 | ✅ | `after_600/1200/4000/8000.png`、`multi.png`：楼影横过街道、落在对面楼上，玩家（骑手 + 箱子）的影子落在路面；`zoom_4000.png`：受光楼面、楼投在楼上的影子都没有条纹；`zoom_1200.png`：影子接地，边缘是软的。俯视 `top_2400.png`：每栋楼都朝背光方向（右上）投影子，左下长斜带是一栋约 190 m 高的楼的影子。`actors.png`：`city_car_hit` 第 630 步（灯杆的影子斜在人行道上，汽车的影子在车身下）、`city_swarm_hit` 第 1440 步（灯杆和灯箱的影子、横穿骑手和玩家各自的影子）。杂物没有单独截近景 |
| A5 | 🎮 | 纹素对齐有单元测试；渐隐：`top_edge_crop.png`（`shadow.radius=60` 俯视，阴影只在玩家周围，边缘过渡约 6 m）。**没做**连续两帧对比（相机在动，像素差分不出闪烁），骑起来闪不闪请人看 |
| A6 | 🎮 | 碗在箱底投影（`strip_bowl.png` 右：碗左侧的月牙影）✅。默认灯向下纸盒和薯条整盒在右壁的影子里，看不出薯条自己的影子；汤面上这一帧没有碗沿的影子（灯高度角约 60°，碗沿的影子落在碗内壁上）。`strip_boxlight.png`：灯向 (0.3, 0.5) 默认 / (−0.3, 0.5) / (0.15, 0.25) / (−0.25, −0.3)；`strip_bowl2.png` 左：(−0.3, 0.5) 时薯条之间、薯条和纸盒底都有细影子，碗的影子落向纸盒。默认值请人选 |
| A7 | ✅ | Release、可见窗口快进 `delivery` 6000 帧，交替 3 轮：改前 8913 / 8919 / 8916 ms，改后 9630 / 9628 / 9645 ms，约 +0.12 ms / 帧（`out/t021/timing.txt`） |
| A8 | ✅ / 🎮 | `--set shadow.enabled=0 --set boxview.shadow_enabled=0` 的第 2400 步截图和改前 exe 同帧逐像素相同（1 440 000 像素，0 个不同，`off_2400.png` vs `before_2400.png`）。范围、偏移、PCF 都在 F1 里（`shadow.*`、`boxview.shadow_*`）；深浅、软硬由人拍板 |

**12/6 第二轮复查**（产物在 `out/t021b/`）

| 验收 | 结果 | 证据 |
|---|---|---|
| A1 | ✅ | Debug、Release 0 警告；单元测试全过（数量不变，这一轮没加测试） |
| A2、A3 | ✅ | 45 条回放退出码全 0，日志 0 条 `[GL ERROR]` / `[SHADER ERROR]`，`[GL WARN]` 只有截图回读的性能提示 131154（第一轮也有）；45 条 CSV 和第一轮基线逐字节相同（`reg/`） |
| A4 | ✅ | 人调的参数下 `city_final.png`（delivery 第 2400 步）：街道大半受光，玩家影子落在路面 |
| A6 | ✅ / 🎮 | 主光 + 补光：`strip_fill_bowl.png`、`strip_fill_full.png`（从左到右：第一轮 / 只有主光 / 补光 0.8 / 1.2）。碗只有一道影子（落向右边），纸盒和薯条受光，薯条之间有细影子，左壁的影子被补光提亮但还看得出。补光强度请人看 |
| A7 | ✅ | Release `delivery_full` 6000 步、交替 3 轮（`timing.txt`）：关掉阴影 4684 / 4672 / 4676 ms，第一轮参数 5050 / 5035 / 5017 ms，人调的参数 5057 / 5095 / 4973 ms。阴影图从 4096² 变成 5980² 没有测出差别（在噪声以内）；阴影整体约多 7–8% 时间 |
| A8 | ✅ | 箱子切回一盏灯（`--set boxview.light_sun=2.8 --set boxview.fill_sun=0` + 第一轮的城市参数）时，delivery 第 2400 步和第一轮同帧逐像素相同（`city_ref_new1.png` vs `city_ref_old.png`，144 万像素 0 个不同）：`pbr.glsl` 的重构没改变城市画面；box_test 也逐像素相同（`box1_only.png`，当时灯还在右边） |

- 显存：城市阴影图 5980² × 4 字节 ≈ 143 MB（第一轮 64 MB），箱内 16 MB；补光没有阴影图。
- 撤掉的那版（两盏灯各一张阴影图）截图留在 `box2_*.png`、`strip_box2_*.png`，可以看到双影。

学习报告的两个实验自己先跑过：`exp1_strip.png`（偏移全 0：楼面、路面出条纹）、`exp2_strip.png`（法线偏移 8：楼影的边挪开约半米）。

**自评**
- 和 tech-spec 一致（一张 4096² 方向光阴影图、正交投影跟随玩家、PCF；箱内独立阴影图）。补充了实现细节，已写回 tech-spec §6。
- **观感变化大**：太阳高度角 35°、楼高，街道大半在楼影里，城市整体比 T019 暗了一截（`before_2400.png` vs `after_2400.png`）；影子里只剩环境光，是偏蓝的灰。物理上是对的，要亮一点可以提高 `light.elevation`（学习报告实验 4）或者调环境光——都是人定的风格。
- 技术债：只有一级阴影（人调后前方约 103 m 以外没有影子；近处清楚和远处有影子不能两全，要 CSM）；路缘没有影子（地面块不进阴影图）；汤不投影。
- 性能：+0.12 ms / 帧（第一轮）；人调的 5980² 没测出更慢；显存多约 143 MB + 16 MB（箱内）。
- **验收**：12/6 人在聊天里说「验收通过了」（A5、A6、A8 的 🎮 部分由人确认；补光强度按默认 0.8 接受）。
- 第二轮自评：把「一左一右两个灯」直接理解成两盏都投影子，没先问清楚是不是补光，多做了一版再撤掉。以后观感需求有两种读法时，先用一句话确认。

## 学习报告

[L023 · 阴影：把相机搬到太阳上，再用一次 Z-buffer](../learn/L023-T021-shadow-mapping.md)
