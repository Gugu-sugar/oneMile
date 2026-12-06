# T020 IBL + 天空盒

| 项 | 值 |
|---|---|
| 状态 | 完成（12/6 计划批准：Q52-B、Q53-A，D081、D082；12/6 实现完成、验收通过，D083） |
| 周 | W4（剩 12/6 下半天、12/7、12/8；排期见 Q54） |
| 依赖 | T019（PBR、HDR 画布、`pbr.glsl` 的环境光函数、着色器 `#include`）、T021（阴影：影子只挡直射，环境光照常）、T004（箱子画面） |
| 需先审计划 | 是（天空从「屏幕上的渐变」换成「按方向的天空盒」，整个画面的环境光和高光都会变；箱内的环境怎么定要人选，Q52） |
| 预估 | 中–大（约 1–1.5 天：天空盒烘焙 + 画天空 0.3 天；辐照度图、预滤波图、BRDF LUT 0.4 天；接入城市和箱子、对亮度 0.3 天；检查、文档、学习报告 0.4 天） |
| 对应需求 | design.md「技术点」表：天空盒与环境反射（城市天空，液面和铝箔上的反射）必做；基于物理的材质（必做） |
| 相关决定与发现 | D012（画面风格）、D077（IBL 另开 T020；环境光先用半球近似，T020 只换这一个函数）、D078（观感：曝光、环境光强度、ACES 由人定）、D079（太阳方向）、D080（箱内主光 + 补光）、D081（箱内环境用烘焙的「箱内环境图」，Q52-B）、F001（画天空的代码重复）、F026（人的想法：画风以后往写实升级） |

## 目标

1. **天空盒**：程序化天空（按方向的渐变 + 太阳），烘焙成一张 cubemap，画在城市的背景上。相机抬头低头、左右转，天空跟着世界走（现在的天空是贴在屏幕上的渐变，和视线方向无关）。
2. **IBL（基于图像的光照）**：用同一张 cubemap 预计算三样东西，替换 T019 的半球光近似：
   - **辐照度图**（漫反射）：每个法线方向「整个半球的天光加起来有多少」；
   - **预滤波环境图**（镜面反射）：按粗糙度分 mip，越粗糙越模糊；
   - **BRDF LUT**（split-sum 的第二项）：替换 Karis 的解析拟合 `envBrdfApprox`。
3. 汽车漆、车窗、灯杆这类光滑表面能看出天空的倒影（上亮下暗、朝太阳那侧更亮），粗糙的楼房和路面只是环境光的颜色、方向更对。

## 范围

- 范围内：
  - `src/gfx/ibl.{h,cpp}`（新）：cubemap（RGBA16F）+ 渲染到 6 个面的工具；预计算辐照度图、预滤波环境图（带 mip）、BRDF LUT；`bind(单元)`；天空参数变了（tuning 热改）就重新烘焙
  - `src/gfx/sky.{h,cpp}`（新，顺带解决 F001）：画天空盒（采样 cubemap，深度放在最远处）；sandbox 和 ride_flat 共用，删掉两份重复的天空代码
  - 着色器（新）：`shaders/ibl/cube.vert`、`sky_bake.frag`（程序化天空 → cubemap）、`irradiance.frag`、`prefilter.frag`、`brdf_lut.frag`；`shaders/skybox.{vert,frag}`
  - `shaders/common/pbr.glsl`：`shadePbr` 的环境光部分改成采样辐照度图、预滤波图、BRDF LUT；**函数签名不变**，调用它的着色器不用改；保留半球光作为退路（`ibl.enabled = 0` 时用回 T019 的写法，方便对比和排错）
  - `src/game/scenes/ride_flat.cpp`（及继承它的 city、delivery、road_test、playtest）：烘焙、画天空盒、绑定 IBL 纹理；`src/game/scenes/sandbox.cpp`：换成 `gfx::Sky`
  - `src/box/box_scene.{h,cpp}`：箱内的环境（D081：烘焙一张「箱内环境图」）
  - tuning 新增：`ibl.*`（开关、各贴图边长、漫反射和镜面强度系数）、`sky.*`（太阳圆盘大小和亮度、光晕、地平线以下的颜色）
  - 单元测试：`tests/unit/` 加 cubemap 方向 ↔ 面和 UV 的换算、Hammersley 序列、BRDF LUT 的 CPU 参考值（几个点和着色器结果对比，误差 < 1%）
  - 文档：`docs/algorithms/ibl-skybox.md`（新）、tech-spec §6、学习报告 L024
- 范围外：
  - **汤面的倒影**：`soup.frag` 现在用解析的「箱口 / 箱壁」倒影（T006 修订 2，`soup.reflect_sky` 是人定的），换成采样环境图是「液体着色」卡的事
  - 铝箔、餐具的金属材质（「材质」卡；本卡做完后它们只要把 `uMetallic` 调高就会自动有反射）
  - 反射探针、屏幕空间反射（汽车漆里看不到旁边的楼，只看得到天空）、昼夜变化、云
  - 泛光（W5）
  - 不改任何模拟代码：CSV 必须和改前逐字节相同

## 验收标准

- [x] A1 Debug、Release 编译 0 警告；单元测试全部通过（含新增的 cubemap 方向、Hammersley、BRDF LUT 参考值）
- [x] A2 45 条回放（7 种场景）都能跑，0 条 `[GL ERROR]`、0 条 `[SHADER ERROR]`
- [x] A3 模拟不受影响：全部回放的 CSV 和改前逐字节相同
- [x] A4 天空盒跟着视线走：`city` 同一位置相机朝 4 个方向、抬头 / 低头各截一张，地平线始终在真实的水平线上，朝太阳的方向能看到太阳和光晕（截图拼图）
- [x] A5 IBL 起作用：同一帧 `ibl.enabled=0`（T019 的半球光）和 `=1` 并排；再拍一排「粗糙度 0 → 1」的测试球（sandbox，金属 / 非金属各一排），光滑的球上能看到天空和地平线的倒影，越粗糙越模糊（截图）
- [x] A6 默认参数下 `delivery` 同一帧整体亮度和改前（T021 完成时）相近，不发白也不发灰；**天空看得到深蓝，城市（阳面、阴面、路面）不比改前更蓝**（人 12/6：「喜欢深蓝，反而城市希望不太蓝」）。截图对照 + 区域平均颜色的蓝色占比 🎮 观感由人拍板
- [x] A7 保温箱画面：碗、薯条、纸盒、湿痕正常，环境光来自「箱内环境图」（D081）：光滑的碗上看得出箱口亮、箱壁暗（截图 + 环境图展开成十字形的调试图）
- [x] A8 性能：启动时预计算 ≤ 200 ms（日志打印耗时）；Release `delivery` 帧时间增加 ≤ 0.3 ms（和改前交替量 3 轮）
- [x] A9 热重载：F1 里改 `sky.*` 或太阳方向，天空盒和环境光一起更新（日志打印「重新烘焙」）

## 人工备注

- 12/6 验收（聊天）：「很好，太阳参数我调过了，可以验收」。人调的 `sky.sun_size` 0.666、`sky.glow` 0.152、`sky.glow_pow` 655.144 写成代码默认值（D083）；天顶色保持原样，接受现在的天空深浅。
- 同时提：「太阳高度我觉得可以多保留一点参数作为时间段区分（低高度下车漆特别好看，但是场景全是阴影很黑，看来还得做路灯，以后再说）」→ F027。

---
## 模型理解

### 1. 复述目标

design.md 技术点表里「天空盒与环境反射」是必做，用在「城市天空，液面和铝箔上的反射」。本卡做**城市天空 + 整套 IBL 管线**；液面（汤）和铝箔是后面「液体着色」「材质」两张卡的事，它们只需要采样本卡做好的环境图。D077 已经定了接口：T019 的环境光是半球近似，T020 只换 `pbr.glsl` 里的这一个函数。

### 2. 实现计划

① **天空烘焙**（`shaders/ibl/sky_bake.frag`）：对 cubemap 每个面的每个像素算出世界方向 `d`，天空颜色按 `d.y`（仰角）决定：
- 地平线以上：`mix(sky.horizon, sky.zenith, smoothstep(0, 1, 仰角映射))`，沿用人现在调好的两种颜色（在 sRGB 里插值后解码，和现在的画法一致）。仰角映射 `pow(仰角 / 90°, sky.blend_pow)` 让离地平线约 15–20° 就到深蓝（人喜欢深蓝，骑行画面上半部分要看得到），`sky.blend_pow` 可调；
- 太阳：方向 = `light.azimuth / elevation`，在 `d·L` 接近 1 的地方加一个小圆盘 + 一圈指数衰减的光晕（`sky.sun_size`、`sky.sun_glow`）；
- 地平线以下：`sky.below`（默认取地面色 × 太阳照亮的亮度，见风险 4）。
- 写进 512² RGBA16F 的 cubemap，生成 mip。
- 暗角（`sky.vignette`）是屏幕空间的效果，天空盒里去掉（见风险 2）。

② **画天空盒**（`gfx::Sky` + `shaders/skybox.*`）：一个全屏三角形，用逆 `proj·view`（去掉平移）把每个像素还原成视线方向，采样 cubemap；深度写成最远处（`gl_FragDepth = 1` 或 `depth = w`），在不透明物体之前画。sandbox 也用它（F001）。

③ **辐照度图**（`irradiance.frag`，32²）：对每个法线 n，在半球上均匀取样做余弦加权积分
`E(n) = ∫ L(ω) (n·ω) dω`，存 `E/π`（这样着色器里漫反射 = kd · albedo · 采样值，和 T019 的 `hemisphere(N)` 单位相同）。

④ **预滤波环境图**（`prefilter.frag`，128²，5 级 mip 对应粗糙度 0、0.25、0.5、0.75、1）：GGX 重要性采样（Hammersley 低差异序列，每像素 512 个样本），按「N = V = R」的近似（Karis 2013 split-sum 第一项）；采样时按 PDF 选源 mip，防止亮点变成噪点。

⑤ **BRDF LUT**（`brdf_lut.frag`，256² RG16F）：横轴 N·V，纵轴粗糙度，存 split-sum 第二项的 (A, B)；环境镜面 = 预滤波值 × (F0·A + B)。IBL 用的几何项 `k = α²/2`（和直射光的 `(r+1)²/8` 不同，学习报告里讲为什么）。

⑥ **`pbr.glsl` 换环境光**：
```
diffuseEnv  = kdEnv · albedo · irradiance(N)              · uIblDiffuse
specularEnv = prefiltered(R, roughness) · (F0·A + B)      · uIblSpecular
```
`uIblDiffuse`、`uIblSpecular` 由 C++ 设：城市 = `light.ambient_intensity × ibl.diffuse / ibl.specular`（人定的 1.494 意思不变，仍是「环境光整体有多强」）。
**天空深蓝、城市不太蓝**（人 12/6）：看得见的天空和照亮城市的环境光分开控制。① 烘焙 IBL 源图时，地平线以下是被太阳照亮的灰色地面，朝侧面、朝下的面会收到一部分不偏蓝的地面反光（真实街道里阴影面也是这样）；② 环境光（漫反射和镜面）再过一道去饱和 `ibl.saturation`（0 = 灰、1 = 原样，按亮度保持的方式混向灰色，默认按截图定在 0.4–0.6），只作用于照明，天空盒本身不受影响。`ibl.enabled = 0` 时走回 T019 的半球光，方便 A5 对比。IBL 的三张图固定在纹理单元 6、7、8（5 是阴影图）。

⑦ **箱子**（D081，Q52 选 B）：箱子是一个开口朝上的盒子，里面看到的「环境」主要是箱壁，箱口外才是亮处。用同一套烘焙管线，但 `sky_bake.frag` 换成「箱内环境」模式：从箱子中心看出去，打到箱口 → 亮（`soup.reflect_sky` 的那个亮度概念，不复用人定的值，另设 `boxview.env_open`），打到箱壁 → 暗（`boxview.env_wall`），边缘柔化。和汤面倒影（`soup.frag` 的 `boxRadiance`）是同一个模型，只是这次烘焙进 cubemap，碗、纸盒、薯条、以后的铝箔都能用。烘焙一次（箱子尺寸不变时不重烘）。

⑧ **对亮度**：天空盒换了以后，环境光的颜色从 `light.ambient_sky / ground`（两种固定颜色）变成「真正的天空颜色积分」，亮度和色调都会变。和 T019 一样，用截图区域平均颜色把 `ibl.diffuse`、`ibl.specular` 对到改前（T021 完成时）附近；**不动人定的 `light.ambient_intensity`、`post.exposure`**。`light.ambient_sky / ground` 在 IBL 开着时不再使用（保留给 `ibl.enabled = 0`），说明里写清楚。

⑨ **文档和学习报告**：`docs/algorithms/ibl-skybox.md`（渲染方程 → 拆成漫反射和镜面 → 辐照度积分 → split-sum 两项 → 重要性采样 → 代码位置）；tech-spec §6 的「天空盒」「PBR」两条改成已实现；L024 从课上的「环境光 = 一个常数 ka」讲到「环境光 = 一张图的积分」。

### 3. 风险与不确定点（括号里是默认假设）

1. **天空的观感会明显变**（Q53）。现在的天空是贴在屏幕上的：屏幕底部永远是地平线色、顶部永远是天顶色。换成天空盒后，骑行相机略微向下看，屏幕上能看到的天空只是地平线附近那一条。人 12/6 说喜欢深蓝，所以要让深蓝出现在画面里。（默认：方案 A，沿用人调的两种颜色、按真实仰角插值，`sky.blend_pow` 让离地平线约 15–20° 就到深蓝；放截图让人定。）
2. **暗角**（`sky.vignette` 0.6）是屏幕空间的效果，跟着天空盒走会很怪。（默认：天空盒不再做暗角；`sky.vignette` 保留给 `ibl.enabled = 0` 的老画法。暗角真要的话应该放进后处理，对整个画面做，那是 W5 泛光那一步的事，不在本卡。）
3. **环境光的颜色会变**：现在 `light.ambient_sky` (0.35, 0.42, 0.55) 和天空颜色是两套独立调的颜色；IBL 后环境光 = 天空本身的积分，天顶色 (0.16, 0.30, 0.55) 更蓝更深，阴影面会比现在更偏蓝，而人要的是城市**不太蓝**。（默认：用计划 ⑥ 的「地面反光 + `ibl.saturation` 去饱和」把城市的蓝压到不超过改前；不动 `sky.horizon / zenith`。物理上纯天光照明就是偏蓝的，去饱和是为画面让步，学习报告里说明。）
4. **地平线以下是什么**：天空盒的下半球在城市里看不见（被地面挡住），但它决定了朝下的面（车底、楼的挑檐下）和光滑表面倒影里的下半部分。（默认：`sky.below` = 地面色 × 太阳照亮的亮度 / π，相当于「被太阳照着的灰色地面」，和现在的 `light.ambient_ground` 意思相同；地平线处柔和过渡。）
5. **太阳要不要进 IBL**：太阳已经是直射光（并且有影子），再在环境图里放一个很亮的太阳，会把太阳算两遍、而且影子里的东西也会被「环境里的太阳」照亮。（默认：画在天空盒上的太阳只给眼睛看；烘焙 IBL 用的那张图里把太阳圆盘去掉，只留光晕。实现上是两张 cubemap：显示用 512²，IBL 源图不带圆盘，可以小一些，256²。）
6. **城市里看不到楼的倒影**：环境图只有天空，汽车漆里映出的是天空，即使旁边是一栋楼。在楼的阴影里，IBL 的天光也照样很亮（没有遮挡）。这是 IBL 的固有局限（要反射探针或 SSAO/SSR 才能解决，都不做）。（默认：接受，学习报告里讲清楚。）
7. **箱内环境**：已定 B（D081）。
8. **预计算的耗时**：辐照度 32² × 6 面 × 每像素约 2500 次采样、预滤波 128² × 6 × 512 次，在 GPU 上都是毫秒级。热改 tuning 时会重新烘焙，拖滑块时可能一卡一卡。（默认：烘焙放在帧开头，同一帧内最多一次；拖动时 0.1 s 内只重烘一次。）
9. **箱子 FBO 和城市画布都已经是 RGBA16F**（T019），天空盒直接画进去就行，不用改输出链路。

### 4. 自测方案

| 验收 | 怎么验证 |
|---|---|
| A1 | Debug / Release 全量编译看警告；`ctest` |
| A2、A3 | 改前用当前提交存 45 条回放的 CSV 到 `out/t020/base/`，改后逐个 `cmp`；日志 grep `[GL ERROR]`、`[SHADER ERROR]` |
| A4 | `city` 加一个只在调试时用的 `--set cam.debug_yaw=` / `cam.debug_pitch=`（如果相机已有类似参数就用现成的）拍 6 张拼图 |
| A5 | `--set ibl.enabled=0/1` 同帧对比；sandbox 加一排测试球（F1 开关 `sandbox.ibl_spheres`，默认关） |
| A6 | 和 `out/t020/before_delivery.png` 同一回放同一步数并排；PowerShell 统计天空、路面、楼的阳面、阴面的平均颜色 |
| A7 | `box_test` 和 `delivery` 箱子那一格截图，Q52 选 B 时再拍「箱内环境图」展开成十字形的调试图 |
| A8 | 日志打印预计算耗时（`glFinish` 前后计时）；帧时间改前改后交替 3 轮 |
| A9 | 运行中 `--set` 不行（只在启动时），改用热改 `config/tuning.json` 的 `sky.sun_size`，看日志和截图；测完还原 tuning.json（cmp 确认） |

## 实施记录

12/6 一天做完，按计划 ①–⑨ 的顺序。

- **新文件**：
  - `src/gfx/ibl.{h,cpp}`：纯函数（cubemap 方向 ↔ 面、Hammersley、GGX 重要性采样、BRDF 积分、Karis 拟合、箱口比例 `openingFraction`）；`CubeMap`（RGBA16F + mip）、`renderToCube`（把一个面挂到 FBO 上画全屏三角形）、`Ibl`（辐照度图 32²、预滤波图 128² × 5 级、BRDF LUT 256²；LUT 只算一次并读回 20 个点和 CPU 版对照）、`setIblUniforms` / `bindIblTextures`（没准备好时绑 1×1 占位纹理）。
  - `src/gfx/sky.{h,cpp}`：`gfx::Sky`：烘天空盒（512²，带太阳圆盘）+ IBL 源图（256²，不带圆盘），参数或烘焙着色器的程序号变了才重烘；`drawCube`（天空盒）和 `drawGradient`（旧的屏幕渐变）。
  - 着色器：`shaders/common/ibl.glsl`、`shaders/ibl/{sky_bake,box_env,irradiance,prefilter,brdf_lut}.frag`、`shaders/skybox.frag`（顶点着色器都借用 `sky.vert` 的全屏三角形，计划里的 `cube.vert` 没有必要，没建）。
  - `tests/unit/test_ibl.cpp`（6 个用例）。
- **改动**：
  - `shaders/common/pbr.glsl`：环境光抽成 `ambientPbr`：`uIblOn` 时查三张图，否则走 T019 的半球光；加 `iblDesaturate`。`shadePbr` 签名不变，调用它的着色器一个没改。
  - `src/game/scenes/ride_flat.{h,cpp}`：`updateSkyAndIbl`、`drawSky`（挪到相机定好之后画）、`drawTestSpheres`；`applyFrameUniforms` 设 IBL。tuning 新增 `sky.blend_pow / sun_disk / sun_size / glow / glow_pow`、`ibl.*`（8 项）。
  - `src/box/box_scene.{h,cpp}`：`updateEnv`（D081）：箱壁亮度 = `light_ground`，箱口亮度按「朝上的面仍收到 `light_sky`」反推（箱口占朝上半球 29.6%，箱口 0.61）；`setBoxLights` 设 IBL。tuning 新增 `boxview.ibl / ibl_specular / env_soft_mm / env_size`，`light_sky / light_ground` 只改了说明。
  - `src/game/scenes/sandbox.{h,cpp}`：换成 `gfx::Sky::drawGradient`（F001）。
  - `config/tuning.json`：新增项自动补全后，把 `sky.blend_pow` 改成 0.15、`ibl.diffuse` 改成 0.75（都是本卡新加的项）；`sky.vignette`、`boxview.light_sky / ground` 只改了说明。人定的项一个没动。
- **和计划不一样的地方**：
  - 测试球放在 ride_flat（车前方，`ibl.test_spheres`），不在 sandbox：sandbox 是 2D 俯视场景，没有 3D 相机。sandbox 只用 `gfx::Sky` 的屏幕渐变。
  - 计划写「拖动滑块时 0.1 s 内只重烘一次」。实测一次重烘城市约 6–8 ms、箱子约 5 ms，没加节流。
  - `sky.blend_pow` 计划默认 0.3，按截图改成 0.15：0.3 时骑行画面里那条天空是 (65, 107, 165) 的浅蓝，0.15 时 (28, 76, 148)。改前那种 (0, 33, 87) 的深蓝一半来自屏幕暗角（天顶色本身经过色调映射只有 (11, 65, 141)），要再深只能把 `sky.zenith` 调深——这是人的颜色，留给人选（见检查记录的对比图）。
  - 单元测试原计划「BRDF LUT 和 Karis 拟合误差 < 几个百分点」：实测光滑处差到 0.15（拟合本身偏低），改成检查真表的性质（收敛、能量守恒、单调）；GPU 和 CPU 的对照放到运行时自检（日志）。
- **对亮度**（`ibl.diffuse`，不是人定的项）：同帧截图区域平均（`out/t020/avg.ps1`）。0.75 时阴影面亮度和改前一致：第 1200 步蓝色楼面 luma 74 / 74，第 2400 步阴影里的楼 94 / 94；受光路面 174 / 181（略暗 4%）。

## 检查记录

改前基线：改前的 Release exe（`out/t020/delivery_before.exe`）+ `git archive HEAD shaders config`（`out/t020/before_root`），45 条回放的 CSV 和日志在 `out/t020/base/`。

| 验收 | 结果 | 证据 |
|---|---|---|
| A1 | ✅ | Debug、Release 编译 0 警告；单元测试 220/220（新增 6 个：cubemap 方向往返、面的朝向、Hammersley、GGX 采样、BRDF 积分的性质、箱口比例含解析对照）。运行时 BRDF LUT 自检：20 个点 GPU 和 CPU 最大误差 0.0005 |
| A2 | ✅ | 45 条回放（7 种场景）全部 exit 0，日志 0 条 `[GL ERROR]` / `[SHADER ERROR]` / `[GL WARN]`（`out/t020/reg/`） |
| A3 | ✅ | 45 个 CSV 和改前逐字节相同 |
| A4 | ✅ | `out/t020/strip_sky_dirs.png`：太阳压低到 12°（只为拍这张，`--set light.elevation=12`）朝前看、侧前方抬头看、低头看，太阳圆盘和光晕在天上对应位置，地平线水平；`out/t020/cmp_up.png` 抬头看对比改前 |
| A5 | ✅ | `out/t020/strip_spheres.png`（左 `ibl.enabled=0`、右 =1）：IBL 开着时上排金属球左边像镜子，映出蓝天、灰地和地平线，往右越来越糊；关着时只有太阳的高光点 |
| A6 | ✅ 人确认 | `out/t020/cmp_sky.png`（改前 / blend_pow 0.3 / 0.15（默认）/ 0.15 + 天顶色 (0.08, 0.18, 0.40)）。阴影面亮度和改前相同，蓝色占比 0.498 → 0.480、0.402 → 0.390（城市不比改前蓝）；天空比改前浅（见上一节）。人 12/6 验收：天顶色不改，太阳和光晕按人调的值（D083） |
| A7 | ✅ | `out/t020/strip_box.png`：箱底、碗、薯条和改前几乎一样（辐照度图朝上 0.214 / 目标 0.22、朝下 0.055 / 0.056）；竖直的箱壁变暗（95 → 79），因为它主要「看到」对面的暗箱壁。白瓷碗是非金属，箱口的倒影只有约 4%，看不出（`strip_bowl_glossy.png`：碗调到粗糙度 0.05，箱内 IBL 关 / 开，碗那一块的平均颜色 (185, 175, 167) / (184, 174, 166)），金属的铝箔才会明显——留给材质卡 |
| A8 | ✅ | 预计算：天空 2.5 ms + 城市 IBL 5.9 ms + 箱子 IBL 5.3 ms（日志）。Release `delivery_full` 6000 步交替 3 轮：改前 6578 / 6512 / 6552 ms，改后 6801 / 6801 / 6822 ms，多约 260 ms（含一次性的着色器编译和烘焙），摊到每帧 < 0.05 ms |
| A9 | ✅ | 运行中把 tuning.json 的 `sky.sun_size` 改成 2.0：日志「tuning 已重载」后紧跟「天空盒烘焙 0.7 ms」「IBL（城市）预计算 4.4 ms」（`out/t020/hot.log`）；测完 tuning.json 已还原，cmp 确认 |

- **sandbox（F001）**：改前改后同一帧截图只有调试面板里的帧率数字不同（216 个像素），天空逐像素不变。
- **自评**：
  - 和 tech-spec 一致（程序化天空烘成 cubemap、同时供 IBL 用；只替换 `pbr.glsl` 的环境光）。tech-spec §6 已同步。
  - 技术债：太阳圆盘的亮度、光晕大小是凭截图定的默认值；改太阳大小也会重做 IBL（IBL 源图不含圆盘，其实不用重做，代价约 5 ms，没优化）。
  - 汤面的倒影仍是 `soup.frag` 自己的解析模型，和箱内环境图是同一个模型但两套代码，「液体着色」卡统一。
  - 环境图里只有天空：楼的阴影里天光没被挡（没有环境光遮蔽），车漆映不出楼。

## 学习报告

[L024 天空盒和 IBL：环境光从「一个常数」变成「一张图的积分」](../learn/L024-T020-ibl-skybox.md)
