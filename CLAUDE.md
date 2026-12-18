# CLAUDE.md —— 模型入口

本项目是图形学大程《送外卖模拟器》：C++20 + OpenGL 4.5 手写的 3D 驾驶 + 物理模拟游戏 demo。1 名开发者（下称“人”）+ 大模型（下称“模型”）协作，周期 11/11–12/22。

## 开工前必读（每次会话、每个任务都要读，不得跳过）

1. **`docs/BOARD.md`** —— 人机交互接口。当前状态、人给你的指令、待决问题都在这里。**先读它再做任何事。**
2. **`docs/WORKFLOW.md`** —— 七步工作流、汇报模板、自检清单。
3. 当前任务卡 `docs/tasks/Txxx-*.md`（BOARD 里会指明是哪张）。

读完后，在回复开头用一行说明：「已读 BOARD；本次任务：Txxx / 临时请求；状态：……」。

## 按需查阅（用到再打开，不要通读）

| 要找什么 | 去哪里 | 怎么读 |
|---|---|---|
| 需求 | `docs/design.md`（唯一来源） | 只读任务卡引用的段落 |
| 技术方案 | `docs/tech-spec.md` | 只读任务卡引用的段落 |
| 已拍板的决定 | `docs/decisions.md`（索引）→ `docs/decisions/` | 只读任务卡「相关决定与发现」列出的条目 |
| 未处理问题的详情 | `docs/findings.md` | 同上 |
| 场景和回放清单 | `tests/replays/README.md` | 自测时查对应模块 |
| 人当时怎么说的 | `docs/board-archive/` | 按周查，平时不读 |
| 过去的进展和旧汇报 | `docs/devlog/` | 按周查，平时不读 |

## 工作流（细节见 WORKFLOW.md）

**① 读任务卡 → ② 理解 → ③ 实现 → ④ 检查与评估 → ⑤ 更新文档 → ⑥ 学习报告 → ⑦ 汇报与建议**

每个任务都要完整走完七步，不得只写代码不检查，也不得检查完不更新文档。任务卡标了「需先审计划：是」时，做完 ② 就停下，等人在 BOARD 里批准。

**⑥ 学习报告**：人希望在开发中真正学到东西。每张卡完成后，在 `docs/learn/` 写一篇通俗报告，从课上的基本原理（光栅化、相机、变换、光照）出发，搭一座通向本次工程代码的桥。规则见 `docs/learn/README.md`。开工时按 WORKFLOW ⓪ 的命令检查「问答」节，有新疑问先回答。

## 边界

### ✅ 可以直接做
- 在当前任务卡「范围内」的文件里新增、修改代码
- 编译、运行程序、跑回放和截图、读日志，用来自测
- 更新任务卡、BOARD、devlog、backlog 的状态和记录
- 往 `config/tuning.json` **新增**参数（必须写上说明和默认值）
- 起草新任务卡，状态标「草稿」

### ❓ 先问再做（写进 BOARD §3「待人决定」，然后停下或改做别的）
- 需求有歧义，或任务卡与 design.md 矛盾 —— **问，不要猜**
- 需要改动任务卡「范围外」的模块，或者改动明显超出卡片预估
- 引入新的第三方库、联网下载任何东西
- 删除文件，做跨模块的重构，改目录结构
- 修改 `tech-spec.md` 中已定的方案（改完还要在 decisions.md 记一条）
- 修改人已经调过的数值（tuning.json 里标了 `"_owner": "human"` 的项）
- git 提交：人在 BOARD 写「Txxx 验收通过」后才提交；不 push，不改写历史

### ⛔ 禁止
- 修改 `docs/design.md`（只能在 BOARD 里提建议）
- 做 design.md「明确不做」清单里的任何内容；当周必做没完成时动加分项
- 用物理引擎或流体库代替手写的汤、薯条、车辆模拟（这些是评分技术点）
- 声称通过了没实际运行的检查；隐瞒失败、跳过的步骤或已知问题
- 顺手修复任务范围外的问题 —— 记到 `docs/findings.md`，并在 BOARD §4 加一句摘要
- 同一个问题连续尝试 3 种思路都失败后还继续硬试 —— 停下来汇报现状和假设

## 常用命令（在 bash 中、项目根目录下执行；T002a 已验证）

D110 起双击 build/Release/delivery.exe 进入种子 5 正常配送。双击根目录「街道试玩.cmd」走短单路线看第二单面馆，临时关闭车流与骑手群。Debug 和带参数的命令保持原入口。

```bash
CM="/d/Program Files/VisualStudio/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe"
CT="/d/Program Files/VisualStudio/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/ctest.exe"
"$CM" -S . -B build -G "Visual Studio 18 2026" -A x64     # 配置（新增或删除 .cpp 后需要重跑）
"$CM" --build build --config Debug                         # 编译（Release 同理），同时编出 delivery_tests
"$CT" --test-dir build -C Debug                            # 单元测试（doctest）
E=./build/Debug/delivery.exe
$E --help                                                  # 全部参数
$E --frames 60 --screenshot out/shot.png                   # 可见窗口跑 60 帧后截图退出
# 回放 + 无头 + 尽快跑完 + 导出 CSV + 结束时截图（自测的主力命令）
$E --scene sandbox --replay tests/replays/sandbox_drive.txt --fast --hidden --log out/run.csv --screenshot out/run.png
# 确定性检查：同一回放，不同帧率，CSV 必须完全相同
$E --replay tests/replays/sandbox_drive.txt --fps-cap 30 --hidden --log out/a.csv
$E --replay tests/replays/sandbox_drive.txt --fast --hidden --log out/b.csv && diff out/a.csv out/b.csv
$E --record out/my.txt                                     # 人手动操作并录制（关窗口时写入 END）
$E --frames 30 --gl-selftest                               # 确认 GL debug 回调生效
$E --playtest                                               # 试玩模式（T009）：试玩场景 + 自动录制 + 隐藏调试界面
$E --scene city --seed 2                                   # 城市（T010）：种子决定布局，回放时以文件头的 seed 为准；F2 俯视看剔除
$E --scene road_test --replay tests/replays/road_test_sweep.txt --fast --hidden --log out/sweep.csv  # 测试跑道（T012）：10–40 km/h 过减速带、坑洼、马路牙子
$E --scene delivery --replay tests/replays/delivery_full.txt --fast --hidden --set swarm.enabled=0 --log out/full.csv  # 一单闭环（T013）：接单卡片 → 导航 → 光圈停稳 → 结算；不带回放就是自己玩（R 重来这一单，Enter 下一单）
$E --scene city --replay tests/replays/city_light_wait.txt --fast --hidden --log out/wait.csv  # 红绿灯（T015）：等红灯；CSV 看 traffic.*，city 和 delivery 都有灯，F1 面板显示前方灯色和闯红灯次数
$E --scene city --replay tests/replays/city_car_hit.txt --fast --hidden --log out/hit.csv  # 车流（T016）：闯红灯被车撞；CSV 看 cars.* 和 ride.car_hit / ride.slide_speed；tuning cars.enabled = 0 关掉车流
$E --scene city --replay tests/replays/city_crash_40.txt --fast --hidden --set cars.enabled=0 --log out/c40.csv  # --set 组.名=值（D063）：临时覆盖 tuning、不写回文件，可多次；city_ride / city_crash_40 / city_push_walk 回归时都要带这一句
$E --scene city --replay tests/replays/city_clutter_bikes.txt --fast --hidden --set cars.enabled=0 --log out/bikes.csv  # 占道杂物（T017）：撞开一排单车；D075：city_clutter_barrier / light / push / squeeze、city_crash_20、delivery_full / next / detour 这 8 条回归时再带 --set swarm.enabled=0（开着骑手群会撞上骑手）；CSV 看 clutter.* 和 ride.clutter_hit，日志看「碰到杂物」「停下」两行；5 条 city_clutter_* 都要带 cars.enabled=0；tuning clutter.enabled = 0 关掉杂物
$E --scene ride_flat --set ibl.test_spheres=1                # IBL（T020）：车前两排测试球（上金属、下非金属，粗糙度 0 → 1）；F1 切 ibl.enabled 对比半球光；日志有「天空盒烘焙」「IBL（城市 / 保温箱）预计算」和 BRDF LUT 自检
$E --scene ride_flat --replay tests/replays/stain_brake.txt --steps 1124 --hidden --screenshot out/splash.png  # 飞溅粒子（T022）：急刹洒汤，大小不一的液团从碗沿往前飞（D085），落地摊开、溅起小液滴、留下湿痕；CSV 看 splash.*，退出日志有「飞溅粒子统计」；--set splash.enabled=0 退回 T008（旧回放逐字节相同）
$E --scene ride_flat --set boxmat.source=1                  # 箱内材质（T023）：0 程序化贴图（默认）/ 1 CC0 素材（assets/textures/，ambientCG）；boxmat.foil_style 0 揉皱 / 1 保温袋铝膜（默认，参考图拟合，D090）、boxmat.foil_metal 金属度、boxmat.foil_set 换 CC0 铝箔、boxmat.enabled=0 退回纯色；看细节临时加 --set boxview.fov=16 --set boxview.cam_pitch=50
$E --scene ride_flat --set boxview.fov=19 --set boxview.cam_pitch=50   # 箱内容器（T024）：B 样条薯条桶（右后，薯条两层插成一簇 + 斜插一把，低口朝相机 D092；`fries.bucket_stand / bucket_upper / fan_deg / loose_count` 调根数和张开程度，`boxmat.fry_shape=0` 薯条画回胶囊）+ 可乐杯（左后）、塑料盒（右前）、小盘子（左前）；--set box.layout=0 退回 T023 的方纸盒，**45 条回放回归时都要带这一句**（默认布局会改 fries.*、stain.*、splash.*、order.integrity）；cont.* 改位置、尺寸、朝向（按 R 复位后生效）
$E --scene ride_flat --replay tests/replays/stain_slosh.txt --fast --hidden --log out/slosh.csv  # 箱底的汤会流（T025 B）：急刹冲到前壁、加速流回后壁、左转流向右边；CSV 看 stain.cz_cm / cx_cm / mobile_ml / speed_mm_s，退出日志有「箱底液膜统计」；stain.viscosity / pin_mm / advance_mm / relief_* / pin_var 可调（relief、pin、网格按 R 生效）；**旧回放回归时带 --set stain.flow=0**（和 T024 逐字节相同）；T025 A 液膜着色：--set stain.shade=0 退回旧着色对比，stain.film_rough / edge_mm / residue / film_flatten 调外观（看细节加 --set boxview.fov=16 --set boxview.cam_pitch=50）
$E --scene delivery --replay tests/replays/run_three_short.txt --fast --hidden --set order.dist_min=50 --set order.dist_max=60 --set swarm.enabled=0 --set cars.enabled=0 --log out/run.csv  # 一局三单（T026）：箱子开局塞满（薯条 + 可乐 / 汤 + 煎饺 / 酸辣粉），每送一单拿走那一单的；时限、杂物、骑手群逐单加码，第 3 单有交警路口（闯红灯罚款）；超时 order.cancel_s 取消；R 还原本单开始时的箱子；CSV 看 run.* order.canceled police.* food.*；其余 3 条 run_police_fine / run_cancel / run_restart 的额外 --set 见 tests/replays/README.md；**5 条 delivery_* 旧回放回归时带 --set run.enabled=0**
$E --scene city --replay tests/replays/city_swarm_hit.txt --fast --hidden --set swarm.prob=1 --set swarm.cooldown_s=0 --set cars.enabled=0 --log out/swarm.csv  # 骑手群（T018）：离路口 45 m 掷骰（D074：每个路口都可能出）、画面外生成；这条是闯红灯撞上按灯横穿的骑手；CSV 看 swarm.* 和 ride.rider_hit；两条 city_swarm_* 都要带这三个 --set；tuning swarm.enabled = 0 关掉骑手群；--set swarm.lod_tint=1 按 LOD 档位上色（近绿、中黄、远红，汽车也是），退出日志有「骑手 / 汽车 LOD 统计」
# 注意：回放文件头里的 scene 只用来对照报 WARN，不会自动切场景，回放别的场景时一定要带 --scene
# 打包试玩包（产物在 out/playtest_pack/，单独的构建目录，不影响日常开发）
"$CM" -S . -B build/playtest -G "Visual Studio 18 2026" -A x64 -DDELIVERY_PACK=ON
"$CM" --build build/playtest --config Release --target playtest_pack
```
- 退出码：0 正常 / 1 启动失败（参数、场景、回放文件）/ 2 运行中出现意外 GL 错误。
- 日志前缀：`[INFO]` `[WARN]` `[GL ERROR]` `[GL WARN]` `[FATAL]`，自测时 grep `[GL ERROR]`。
- **用 `--steps N` 或回放文件的 `END` 控制时长，不要用 `--frames`**：`--hidden`/`--fast`/`--fps-cap` 会关闭 vsync，帧数和物理时间不再对应。
- 回放文件格式见 `src/core/replay.h` 的注释；测试脚本放 `tests/replays/`（进 git），自测产物一律放 `out/`（不进 git）。截图必须用 Read 打开亲眼看。
- 各场景的启动方式、回放清单、CSV 里看哪些列，以及倾角模型的约定：见 `tests/replays/README.md`。
- 新场景：实现 `core::Scene`，在 `src/game/scenes/register.cpp` 里注册。`fixedUpdate` 里只能读 `InputState`，不能读键盘、时钟或全局随机数（`rand`、`random_device`），否则回放不可复现；需要随机（城市生成、杂物、突发意外）时用场景持有的带种子 PRNG，种子写进回放文件头（tech-spec §5）。
- **调参**：可调数值用 `core::Tuning::instance().def("组.名", 默认, 最小, 最大, "说明")` 登记（在场景构造函数里），用 `f("组.名")` 读取；`config/tuning.json` 会自动补全。带 `"_owner": "human"` 的项是人拍板的，**不得修改**。F1 打开面板。
- **着色器**：放在 `shaders/`，用 `gfx::Shader::load("shaders/x.vert", "shaders/x.frag")` 加载，运行中改动会自动热重载；报错格式是 `[SHADER ERROR] 文件:行:`。T019 起：公共代码放 `shaders/common/`，用 `#include "common/pbr.glsl"` 引入（只展开一层，改了被包含的文件也会热重载）；tuning 和代码里的颜色一律当 sRGB，着色器里解码后在线性空间算光照、输出 HDR，最后由 `gfx::PostProcess` 统一曝光 + ACES 色调映射（D077，`post.*`）。T021 起：接收阴影的着色器再 `#include "common/shadow.glsl"`，`main()` 开头 `if (uShadowPass > 0.5) return;`（阴影 pass 只写深度），`shadePbr(…, sunShadow(vWorldPos, n, uLightDir))`；新物体只要在 `drawWorld()` 里画就自动有影子，不该投影的（发光路标、调试层）用 `viewFrame().shadowPass` 跳过。T020 起：环境光是 IBL（纹理单元 6–8，阴影图是 5），`applyFrameUniforms` / `setBoxLights` 已经设好，用 `shadePbr` 的着色器不用管；`ibl.enabled=0`、`boxview.ibl=0` 退回 T019 的半球光，`ibl.test_spheres=1` 在车前画两排测试球。GL 资源在第一次 `render` 时懒加载（单元测试没有 GL 上下文）。
- 自测时如果临时改了 `shaders/` 或 `config/`，测完必须还原（先备份到 scratchpad，最后用 cmp 确认）。

## 代码约定（摘要，详见 tech-spec.md §代码组织）
- 目录：`src/core` `src/gfx` `src/box` `src/ride` `src/game` `src/ui`；`shaders/`；`config/`；`third_party/`（只放 vendored 源码，不改）；`assets/`（第三方素材，来源和许可写在各目录的 `SOURCE.md`，T023）
- 命名：类型 `PascalCase`，函数和变量 `camelCase`，成员变量 `m_` 前缀，常量 `kName`
- 物理固定步长 120 Hz（箱内子步 240 Hz），渲染与物理解耦；模拟代码不依赖帧率
- 坐标约定（T003 起）：世界 Y 向上，右手系；车头（航向 0）朝 -Z，左转航向增大；车身/箱子坐标系 x 右、y 上、z 后。BoxInput 一律在箱子坐标系里
- 所有可调数值走 `config/tuning.json`，不在代码里写魔法数字
- 核心算法（浅水方程、刚体求解、PBR、阴影）必须写清楚注释，并同步写进 `docs/algorithms/`，保证人答辩时能讲明白
- 代码注释和文档用中文，标识符用英文
