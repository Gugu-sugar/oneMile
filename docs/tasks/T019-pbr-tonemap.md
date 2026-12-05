# T019 PBR + HDR + 色调映射

| 项 | 值 |
|---|---|
| 状态 | 完成（12/5 验收通过；Q50-A、Q51-A，D077；观感 D078） |
| 周 | W4（D040：色调映射跟 PBR 一起放 W4） |
| 依赖 | T010（实例化、`instanced.frag`）、T004（箱子 FBO）、T008（`box_floor.frag` 湿痕）、T016（dream car 双面光照）、T015（亮灯格 `uUnlit`） |
| 需先审计划 | 是（换掉所有物体的光照模型和整条输出链路，整个画面的观感都会变；要给 `gfx::Shader` 加 `#include`；新增后处理模块） |
| 预估 | 中–大（约 1–1.5 天：线性工作流 + HDR 目标 + 色调映射 0.5 天；PBR 着色器和各场景接入 0.5 天；对齐亮度、截图、文档、学习报告 0.5 天） |
| 对应需求 | design.md「技术点」表：基于物理的材质（必做）、后处理（色调映射、泛光）（必做，泛光暂排 W5）；画面风格「城市低多边形加明快色块，箱内写实」 |
| 相关决定与发现 | D012（画面风格：城市同一套 PBR，不用贴图、粗糙度偏高）、D040（色调映射必做、跟 PBR 一起）、F014（深色坑洼对比度低，W4 材质时处理——本卡只记录观察，不改） |

## 目标

把画面从「Lambert + 直接输出」换成**基于物理的渲染管线**：

1. **线性工作流**：所有光照在线性空间里算，最后一步才编码成 sRGB 给显示器（现在没有做伽马，光照的加法和乘法其实是在非线性空间里做的）。
2. **PBR**：Cook-Torrance 微表面模型（GGX 法线分布 + Smith 遮蔽 + Schlick 菲涅耳），金属度-粗糙度工作流（tech-spec §6）。城市物体只用颜色 + 一个粗糙度 / 金属度（D012），汽车漆面比楼房光滑。
3. **HDR + 色调映射**：骑行画面和保温箱都先画进浮点帧缓冲（亮度可以超过 1），再用 ACES 曲线 + 曝光压回屏幕范围（design：「PBR 的高亮度压回屏幕范围」）。W5 的泛光直接接在这条链路上。

## 范围

- 范围内：
  - `src/gfx/shader.{h,cpp}`：支持 `#include "common/xxx.glsl"`（展开一层、路径相对 `shaders/`，被包含的文件改了也触发热重载；报错行号能对回原文件）
  - `shaders/common/color.glsl`（新）：sRGB ↔ 线性
  - `shaders/common/pbr.glsl`（新）：GGX、Smith、Schlick、直射光 BRDF、环境光（见计划 ③）、雾
  - `shaders/post/tonemap.{vert,frag}`（新）：曝光 × 色调曲线（ACES / Reinhard / 不映射，F1 切换）→ sRGB 编码
  - `src/gfx/color.h`（新）：CPU 版 sRGB 编解码和色调曲线（给 uniform 颜色解码用，也用来做单元测试）
  - `src/gfx/framebuffer.{h,cpp}`：可指定颜色格式（RGBA16F）
  - `src/gfx/postprocess.{h,cpp}`（新）：一个 HDR 画布 + 色调映射全屏 pass，画到默认帧缓冲的某一格
  - 着色器改成 PBR：`lambert.frag`（改名不改名见计划）、`instanced.frag`、`ground.frag`、`box_floor.frag`；`sky.frag` 输出线性 HDR
  - `soup.frag`：**只**把输入颜色解码成线性、输出进 HDR；着色模型不动（反射、折射、深度变色是「液体着色」卡的事）
  - 接入：`src/game/scenes/ride_flat.cpp`（骑行格画进 HDR 画布）、`src/box/box_scene.cpp`（箱子 FBO 换 RGBA16F，blit 换成色调映射 pass；箱内灯光常数挪进 tuning）、各 `*_fx.cpp` 和 `city.cpp` / `delivery.cpp` 里按 draw call 设粗糙度 / 金属度
  - tuning 新增：`post.*`（曝光、曲线）、`light.sun_intensity`、`light.ambient_intensity`、`mat.*`（各类物体的粗糙度 / 金属度）、`boxview.light_*`
  - 单元测试：`tests/unit/` 加 sRGB 往返、色调曲线单调且有界
  - 文档：`docs/algorithms/pbr-tonemap.md`（新）、tech-spec §6、学习报告
- 范围外：
  - **IBL、天空盒 cubemap**（Q50 推荐另开 T020）；本卡的环境光仍是半球近似，只是拆成漫反射 + 镜面两部分
  - 阴影、泛光（W5）、自动曝光、MSAA、贴图
  - 铝箔、餐具、包装、餐品的写实材质（「材质」卡）；汤的反射 / 折射（「液体着色」卡）
  - F014 坑洼对比度（材质卡处理）
  - 不改任何模拟代码：CSV 必须和改前逐字节相同

## 验收标准

- [x] A1 Debug、Release 编译 0 警告；单元测试全部通过（含新增的颜色和色调曲线测试）
- [x] A2 6 个场景（sandbox、ride_flat、box_test、city、road_test、delivery）和 playtest 都能跑，0 条 `[GL ERROR]`、0 条 `[SHADER ERROR]`
- [x] A3 模拟不受影响：`sandbox_drive`、`delivery_full`、`city_swarm_hit`、`city_crash_40` 等全部回放的 CSV 和改前逐字节相同
- [x] A4 色调映射起作用：`--set light.sun_intensity=` 调到很亮时，「不映射」截图里大片纯白，ACES 截图里亮处仍有层次、颜色不偏；三张截图（不映射 / Reinhard / ACES）放进检查记录
- [x] A5 默认参数下，`delivery` 同一帧的改后截图和改前（`out/t019/before_delivery.png`）整体亮度、色块相近，不发白也不发灰；车漆、灯杆能看出高光，楼房、路面哑光（截图对照）🎮 观感由人拍板
- [x] A6 保温箱画面也走 HDR + 色调映射：碗、汤、薯条、湿痕显示正常（截图）
- [x] A7 性能：Release `delivery` 帧时间增加 ≤ 0.5 ms（和改前交替量 3 轮）
- [x] A8 热重载：改 `shaders/common/pbr.glsl` 后，包含它的着色器都自动重编译（日志可见）

## 人工备注

（人写）

---
## 模型理解

### 1. 复述目标

design.md 技术点里「基于物理的材质」和「后处理（色调映射）」都是必做；D040 把色调映射排在 W4 跟 PBR 一起。本卡把**光照模型**和**输出链路**换掉，为后面的 IBL、阴影、材质、泛光打底：之后每一项都只是往这条链路上加东西。画面风格不变（D012）：城市还是低多边形色块，只是光照更「对」。

### 2. 实现计划

① **着色器 `#include`**（`gfx/shader.cpp`）：加载时把 `#include "common/x.glsl"` 那一行替换成文件内容（只展开一层，够用；不嵌套），并插入 `#line` 让报错行号指回原文件；被包含的文件也记进热重载的修改时间表。

② **线性工作流 + HDR 画布**：
- `gfx/color.h`：`srgbToLinear`、`linearToSrgb`、`acesFitted`、`reinhard`（CPU 版，单元测试）。
- 约定（Q51 推荐 A）：**tuning 和代码里现有的颜色都当 sRGB**（就是「屏幕上看起来的颜色」），uniform 颜色在 CPU 上解码；实例颜色在 `instanced.vert` 里解码。这样以前调好的颜色意思不变。
- `Framebuffer` 加颜色格式参数；新建 `gfx::PostProcess`：持有一张 RGBA16F 画布 + 深度，`begin(w,h)` 绑定画布，`resolveTo(rect)` 用全屏三角形把画布色调映射到默认帧缓冲的那一格。ImGui 和截图都在默认帧缓冲上，不受影响。

③ **PBR 着色器**（`shaders/common/pbr.glsl`）：
- 直射光（太阳）：`Lo = (kd·albedo/π + D·G·F / (4·N·L·N·V)) · E_sun · N·L`，`kd = (1−F)(1−metallic)`，`F0 = mix(0.04, albedo, metallic)`。D = GGX（α = roughness²），G = Smith + Schlick-GGX（直射光 k = (r+1)²/8），F = Schlick。
- 环境光（IBL 之前的过渡）：漫反射 = 半球光（按法线在地面色和天空色之间插值，和现在一样）× kd·albedo；镜面 = 沿**反射方向**取半球光颜色 × 环境菲涅耳（Schlick 带粗糙度修正）× 一个按粗糙度衰减的系数。T020 换成真正的辐照度图和预滤波环境图时，只改这一个函数。
- 太阳强度：`E_sun = light.sun × light.sun_intensity`。因为漫反射有 1/π，默认 `sun_intensity ≈ π` 才和现在的亮度相当；最后按截图把 `sun_intensity`、`ambient_intensity`、`post.exposure` 对到改前附近。
- 雾在线性 HDR 空间里混（雾色 = 解码后的 `sky.horizon`）；`uUnlit` 的亮灯格改成**自发光**：颜色 × `post.emissive`（> 1，W5 泛光会让它们发光）。
- 双面光照（dream car）、`uOverride*`（俯视调试）保留。

④ **各着色器接入**：`instanced.frag`、`lambert.frag`、`ground.frag`、`box_floor.frag` 改成调用 `pbr.glsl`。湿痕：原来的「变暗 + Blinn-Phong 高光」改成「albedo 变暗 + roughness 变小」，正好是 `box_floor.frag` 注释里预告的写法。`sky.frag` 解码颜色、输出线性。`soup.frag` 只做颜色解码，模型不动。

⑤ **材质参数**：一个 draw call 一种材质，用 uniform `uRoughness`、`uMetallic` 设置，**不改实例数据布局**。默认值（tuning `mat.*`）：楼房、路面、人行道 0.85 / 0；汽车漆 0.35 / 0；灯杆、单车车架 0.45 / 0.8；骑手衣服 0.7 / 0；箱子外壳 0.5 / 0。数值都由人在 F1 里拍板。

⑥ **接入场景**：`RideFlatScene::drawRide` 前 `post.begin`，后 `post.resolveTo(L.ride)`；城市、送单、测试跑道都继承它，不用单独改。`BoxScene::renderTo`：FBO 换成 RGBA16F，`blitToDefault` 换成色调映射 pass；箱内光源的硬编码常数（0.75、0.40、0.20）挪进 `boxview.light_*`。

⑦ **F1 面板 / tuning**：`post.exposure`（曝光，乘在色调映射前）、`post.tonemap`（0 不映射、1 Reinhard、2 ACES，默认 2）、`post.emissive`、`light.sun_intensity`、`light.ambient_intensity`、`mat.*`、`boxview.light_*`。

⑧ **文档**：`docs/algorithms/pbr-tonemap.md`（公式、每个符号的含义、对应代码行）；tech-spec §6 把「后处理（加分项）」改成必做（D040 已定，只是同步描述），写上环境光的过渡方案。

### 3. 风险与不确定点（括号里是默认假设）

1. **观感整体会变**。线性工作流下同样的颜色数值叠加光照后，暗部会更亮、阴影面更「平」，ACES 还会让饱和色略偏暖。（默认：按 Q51-A 把现有颜色当 sRGB，再用截图把亮度对到改前附近；对不齐的地方列给人看，不自己改人调过的颜色。）
2. **人定的 `soup.reflect_sky`（`_owner: human`）**：它的含义是「倒影里箱口外的亮度」，以后要经过色调映射，看起来会比现在暗一点。（默认：不改数值，在检查记录里放改前改后的箱内截图，请人重看。）
3. **IBL 不在本卡**（Q50）。没有环境贴图时，光滑表面的反射只有「天空色 / 地面色」两种，汽车漆的高光主要靠太阳。（默认：可以接受，T020 再补。）
4. **箱子 FBO 现在是 RGBA8 + blit**，湿痕纹理是 R16F 已有先例，RGBA16F 渲染目标在 GL 4.5 是核心功能，风险低。
5. **`#include` 的行号**：Shader 的报错格式 `[SHADER ERROR] 文件:行:` 要继续对。（默认：用 `#line 1 <源串号>` 并在 Shader 里维护串号 → 文件名的表。）
6. **色调曲线选哪条**：tech-spec 写的是 ACES。（默认：Stephen Hill 的 ACES 拟合（RRT + ODT 矩阵版），比 Narkowicz 的单行拟合更准、亮色不过饱和；Reinhard 和「不映射」留作 F1 对比，学习报告里正好用三张截图讲。）
7. **截图（`--screenshot`）读的是默认帧缓冲**，色调映射后的结果，和人眼看到的一样，不用改。

### 4. 自测方案

| 验收 | 怎么验证 |
|---|---|
| A1 | Debug / Release 全量编译看警告；`ctest` |
| A2 | 每个场景 `--steps 600 --hidden` 跑一遍，grep `[GL ERROR]`、`[SHADER ERROR]` |
| A3 | 改前用当前提交把所有回放的 CSV 存到 `out/t019/base/`，改后逐个 `cmp` |
| A4 | `delivery` 同一帧，`--set light.sun_intensity=12` 分别配 `post.tonemap=0/1/2` 截三张，Read 打开看 |
| A5 | 和 `before_delivery.png` 同一回放、同一步数截图并排看；再截 `city` 近看汽车、灯杆 |
| A6 | `box_test` 和 `delivery` 里箱子那一格截图，看汤、薯条、湿痕 |
| A7 | Release `delivery_full` 不带 `--fast` 的 `--fps-cap 0`（或日志里的帧时间统计），改前改后交替各 3 轮 |
| A8 | 运行中 `touch shaders/common/pbr.glsl`，看日志重编译了哪些着色器 |

## 实施记录

12/5 一天做完，按计划 ①–⑧ 的顺序。

- **① `#include`**（`src/gfx/shader.{h,cpp}`）：`expandIncludes` 展开一层，前后插 `#line 1 k` / `#line n+1 0`；`formatShaderLog` 多了按源串号找文件的重载；`m_deps` 记录所有用到的文件和修改时间，任何一个变了就重编译。
- **② 颜色和画布**：`src/gfx/color.h`（CPU 版 sRGB、Reinhard、ACES）；`Framebuffer` 加 `Format::Rgba16f`；新建 `gfx::PostProcess`（`src/gfx/postprocess.{h,cpp}`）和 `shaders/post/tonemap.frag`（顶点借用 `sky.vert` 的全屏三角形）。
- **③ PBR**：`shaders/common/color.glsl`、`shaders/common/pbr.glsl`。环境镜面的 BRDF 积分用 Karis 2014 的解析拟合（`envBrdfApprox`）代替查找表，T020 再换。
- **④ 着色器**：`lambert.frag`、`instanced.vert/.frag`、`ground.frag`、`box_floor.frag` 改成 PBR；`sky.frag` 解码后输出线性；`soup.frag` 只解码颜色、太阳用 E/π；`warn_border.frag` 加 `uOrigin`（边框改画在窗口上）。
- **⑤ 材质**：uniform `uRoughness` / `uMetallic`，默认在 `applyFrameUniforms` 里设；车漆、车窗（`cars_fx.cpp`）、玩家车架、头盔、箱子外壳（`ride_flat.cpp`）单独设，画完改回默认。
- **⑥ 接入**：`RideFlatScene::render` 用 `m_post` 包住 `drawRide`（`drawRide` 不再自己设视口）；`BoxScene` 的 8 位 FBO + blit 换成 `m_post`，箱内灯光挪进 `setBoxLights` + tuning；`SandboxScene` 的天空也经过色调映射（计划外，但不包的话 sandbox 的天空会变暗）。
- **⑦ tuning**：新增 `post.exposure / tonemap / emissive`、`light.sun_intensity / ambient_intensity`、`sky.intensity`、`mat.*`（6 项）、`boxview.light_sun / light_sky / light_ground / rough / bowl_rough`、`stain.wet_rough`；删除被 `stain.wet_rough` 取代的 `stain.gloss`、`stain.shininess`（代码里不再登记，json 里手动删）。`light.sun`、`light.ambient_*` 只改了说明。
- **和计划不一样的地方**：
  - 计划写「uniform 颜色在 CPU 上解码」。实际只有光照、雾、清屏色在 CPU 上解码；物体颜色（`uColor`、`uOverrideColor`）在着色器里解码。这样不用改几十处 `set("uColor", …)`，代价是每个片元多一次 pow，帧时间量不出差别。
  - 灯杆没有单独的材质：灯杆、灯箱、停止线在同一个 draw call 里（T015），要分开得改实例数据，留给材质卡。所以 A5 的「灯杆能看出高光」做不到，改成看车漆。
  - `post.emissive` 计划是 > 1（让灯「发光」），实际默认 1：2.0 时 ACES 把红灯推成橙色，和黄灯分不清（`out/t019/strip_lamp.png`）。
- **调亮度**（不是人调过的项）：用 PowerShell 统计截图各区域的平均颜色，和改前同一帧对：`post.exposure` 1.4、`light.ambient_intensity` 2.0（阴影面的亮度和偏蓝程度最接近）、`boxview.light_*` 2.8 / 0.22 / 0.056。
- **顺带**：`cars.lod_subdiv`（T018）的 json 元数据（min、说明）和代码不一致，程序运行时按代码自动更新了，值没变。

## 检查记录

- 改前截图：`out/t019/before_delivery.png`（`delivery_full` 第 2400 步，Release，1600×900）。不带调试面板的改前图用改前的 exe + `--root out/t019/before_root`（HEAD 的 shaders 和 config）拍：`before_2400.png`、`before_city_car_hit.png`、`before_city_light_wait.png`、`before_stain.png`。

| 验收 | 结果 | 证据 |
|---|---|---|
| A1 | ✅ | Debug、Release 增量编译 0 警告；单元测试 210/210（新增 4 个：sRGB 往返、色调曲线单调有界、ACES 灰色保持灰色、`#include` 展开和报错映射） |
| A2 | ✅ | 45 条回放覆盖 7 种场景（sandbox 1、ride_flat 11、box_test 7、city 19、road_test 1、delivery 5、playtest 1），日志 0 条 `[GL ERROR]` / `[SHADER ERROR]`（`out/t019/after/*.log`）。截图时有 1 条 `[GL WARN] Pixel-path performance`，改前的 exe 截图也有，是读回截图像素引起的，和本卡无关 |
| A3 | ✅ | 45 条回放的 CSV 和改前逐字节相同（`out/t019/base/` vs `out/t019/after/`，`cmp` 45/45） |
| A4 | ✅ | `light.sun_intensity=12`：不映射时骑行格 27.9% 的像素纯白，Reinhard 0%（发灰），ACES 0%（对比更强）。`out/t019/a4_tm0/1/2.png`、拼图 `a4_strip.png` |
| A5 | ✅（人认可，D078） | 亮度：同一帧各区域的平均值（sRGB 0–255）改前 → 改后：上半（天空 + 楼）132.6 → 136.6，下半（路面 + 楼）134.7 → 131.4，蓝通道略高于红通道和改前一致（`after_e1.4_a2.0.png`）。**但画面比改前「平」**：亮面和暗面的差别变小、饱和色变淡（车漆的黄、楼房的奶油色），换成不映射也一样，是线性空间相加 + 每个表面约 4% 的天空反射造成的，不是 ACES（`strip_tm.png`、`strip_paint.png`）。车漆的太阳高光在这个机位不明显，粗糙度越小车身侧面的天空反射越明显（`strip_paint.png`）。灯杆没有单独材质（见实施记录） |
| A6 | ✅（人认可，D078） | 碗、薯条、湿痕正常（`strip_box.png`：左改前、右改后）。**汤变淡**：汤那一块的平均颜色 (212, 154, 104) → (200, 156, 129)，亮度相同但饱和度低了：汤半透明，在线性空间里混合时碗底和倒影的比重变大。汤的着色模型按范围不改，留给「液体着色」卡 |
| A7 | ✅ | Release、可见窗口快进 `delivery` 6000 帧，交替 3 轮：改前 7329–7500 ms，改后 7313–7379 ms（约 1.2 ms / 帧），量不出差别（`out/t019/timing.txt`） |
| A8 | ✅ | 运行中 touch `pbr.glsl`：`lambert.frag`（2 个程序）、`box_floor.frag`、`ground.frag`、`instanced.frag`（2 个程序）0.14 s 内重载，天空和色调映射（只含 `color.glsl`）没动（`out/t019/hotreload.log`）。另外在 `pbr.glsl` 第 50 行、`lambert.frag` 第 16 行故意写错，报错分别是 `shaders/common/pbr.glsl:50`、`shaders/lambert.frag:16`，行号对 |

- **红绿灯**：自发光 2.0 时红灯偏橙，1.0 和改前几乎一样（`strip_lamp.png`：改前 / 2.0 / 1.0 / 0.7）。暗着的灯格以前有一点琥珀色、绿色的底色，现在更接近灰黑。
- **自评**：
  - 和 tech-spec 一致（Cook-Torrance、金属度-粗糙度、ACES）；环境光是 D077 定的过渡方案。
  - 技术债：灯杆等同一 draw call 里的不同材质要改实例数据（材质卡）；汤在线性空间里变淡（液体着色卡）；W5 泛光不能只靠调亮自发光（会变色），要在色调映射前单独提取亮部。
  - 性能：帧时间不变。
- **自测时改过的文件都已还原**：`shaders/common/pbr.glsl` 只 touch 过（`cmp` 和备份相同）；故意写错是在 `out/t019/err_root/` 的副本里做的，已删。

## 学习报告

[L022](../learn/L022-T019-pbr-tonemap.md)：从 Phong 出发，讲线性空间和 sRGB、微表面和 D / G / F、半球环境光、HDR 和色调映射；4 个 F1 实验（过曝时切三种曲线、拖车漆粗糙度、自发光变橙、曝光）。
