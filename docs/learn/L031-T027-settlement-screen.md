# L031 · 结算界面：多视口平滑过渡、层级下车动画、开箱光照与 ImGui 小票

> 对应任务：[T027](../tasks/T027-settlement-screen.md) · 2026-12-11 · 预计阅读 20 分钟
> 读完你应该能：
> ① 说清楚「多视口平滑放大」为什么只改四个整数就能把右下角画面铺满全屏，以及为什么要防止 ImGui 浮在上面
> ② 解释在零件树节点只存旋转的前提下，如何让骑手「真正下车、走到车尾并抬手掀盖」且脚不穿地
> ③ 讲明白箱盖掀开时「直射光 + 阴影方向 + IBL 环境光」怎么协同做出由暗变亮的揭晓感
> ④ 理解为什么结算动画放在固定步长 `fixedUpdate` 推进、以及 Enter 反向动画怎么做到「既好看又不改回放步数」

## 0. 这次做了什么

把 T026 那张几行数字的结算框，升级成完整的「揭晓式结算」：送达停稳后，骑行相机平滑拉到车左后方，骑手下车、跨腿站到地面、走两步到车尾外卖箱旁抬手掀开箱盖；箱内先暗下去模拟盖着，再随开盖由暗变亮、主光从开口扫入，同时右下角的保温箱画面单次渲染平滑放大到全窗口、相机推近并偏左留白；右侧叠出外卖小票（矢量金色五角星、取消/拒收基础费删除线、按固体/液体分组且可热改的顾客评语、第 3 单三单总结表与称号）；按 Enter 进入下一单时，在前 0.8 s 反向合盖缩回上车。

---

## 1. 从课本出发

课上学过的图形学管线里，有三个基本环节这次同时串在了一起：

1. **视口变换（Viewport Transform）**：投影矩阵把 3D 顶点压到 NDC 立方体 `[-1, 1]³`；最后一步视口变换把 `[-1, 1]²` 映射到窗口里的像素矩形 `[x, x+w] × [y, y+h]`。平时它是固定的全屏，多视口就是在同一帧里给不同画面设不同的矩形。
2. **层级变换与矩阵连乘**：一个角色是父子相连的树，每个节点的世界矩阵 = `父矩阵 × T(偏移) · R(欧拉角)`。改动骨盆或肩膀，下方的腿、脚、手会自动跟着走。
3. **光照方程里的直射项 + 环境项**：在 PBR 里，画面亮度 = `直射光 × 阴影可见度 + IBL 漫反射 + IBL 镜面反射`。对于铝箔这种高金属度材质，大部分亮度来自 IBL 镜面反射——只调太阳光强度而不缩放 IBL，画面根本暗不下去。

---

## 2. 核心概念

### 2.1 多视口平滑过渡：不靠放大模糊纹理，而是直接插值视口矩形

**直观想法**：把右下角的保温箱放大到全窗口，有两种做法：
- 做法 A：把小格子截图存成一张纹理，再像拉伸图片一样画大 → 越放大越糊。
- 做法 B：每帧在「右下角矩形 `L0.box`」和「全窗口矩形 `(0, 0, W, H)`」之间插值出一个新矩形 `L.box`，让 `BoxScene::renderTo` **直接以新矩形的原生像素尺寸重画一次**。

我们采用做法 B，并在 [src/ui/layout.cpp](../../src/ui/layout.cpp) 写了纯函数 `computeSettleLayout(t, W, H, params)`，再经 `smoothstep(t) = 3t² − 2t³` 做缓入缓出（起止速度为 0，没有「啪」一下刹停的顿挫）：

```
t = 0（Split）              t = 0.5（过渡中）            t = 1（Settle）
┌────────┬────┐            ┌────────┬────┐              ┌─────────────┐
│        │手机│            │  骑行  │    │              │             │
│  骑行  ├────┤   ──→      │   ┌────┴────┤     ──→      │   全屏箱子   │
│        │箱子│            │   │ 放大箱子 │              │  + 右侧小票  │
└────────┴────┘            └───┴─────────┘              └─────────────┘
```

**一个经典踩坑（初版发生过）**：如果先调用完基类的 `render`（里面既画了 3D 骑行/箱子，又向 ImGui 提交了手机面板和车速表），最后再用 OpenGL 重画全屏箱子，结果会怎样？——**手机面板和车速表会浮在放大后的箱子和小票上面！**
原因是 ImGui 的绘制命令只是先记录在列表里，直到整帧 `scene->render()` 结束后才统一光栅化到最顶层。
修法：把放大过渡直接整合进 [src/game/scenes/ride_flat.cpp](../../src/game/scenes/ride_flat.cpp) 的 `RideFlatScene::render`：
- 每一帧**只调用一次** `m_box.renderTo(L.box...)`（全窗口后甚至跳过骑行 3D pass，省一半 GPU 开销）；
- 一旦放大系数 `ze ≥ 0.03`，跳过 `drawPhonePanel` 和 `drawRideHud`，最后再由虚函数 `drawPostOverlay` 只画小票。

---

### 2.2 层级下车动画：给骨盆子树加平移 + 隔离可动手臂

T018 建好的 `RiderRig` 零件树是这样连的：

```
bike ─┬─ rear_wheel / fork / front_wheel / crank   （车辆，留在原地）
      └─ pelvis ─┬─ torso ─┬─ head                 （骑手，要下车走到车尾）
                 │         ├─ arm_L ─ forearm_L    （T027 新增，kSettle 专用）
                 │         └─ arm_R ─ forearm_R
                 ├─ thigh_L ─ shin_L ─ foot_L
                 └─ thigh_R ─ shin_R ─ foot_R
```

遇到两个工程约束：① `gfx::hier::Rig` 的节点只存欧拉角旋转，没有每帧平移通道；② NPC 和玩家骑行时的手臂是焊死握车把的 6 个方块，且单元测试 `test_lod.cpp` 锁定了 NPC 近档必须是 34 个零件 / 480 个三角形。

**解法非常干净**（[src/game/rider_rig.h](../../src/game/rider_rig.h) `emitSettle`）：
1. **子树平移不改 `Rig`**：算两遍 `m_rig.world`——车辆节点用原车身矩阵 `root`，骑手节点（`node >= m_pelvis`）用 `root * T(pelvisOffset)`。这样 `pelvis` 以及它下面所有的腿、脚、躯干、头、手臂全部一起平移离车，而电瓶车稳稳停在原地。
2. **用 `mask` 隔离可动手臂**：给结算专用的可动手臂挂 `kSettle` mask（值 `16`），握车把的旧手臂保持 `kNpc | kPlayer`。NPC 和正常骑行玩家一个三角形都不多，下车时切到 `emitSettle` 就能松手、摆臂走路、抬双臂掀盖。
3. **角度符号与脚不穿地**：在 `RiderRig` 里大腿自然垂下是 `Rx(0)`（**不是 `π/2`**！初版写错符号导致两条腿平伸插进车头）。骨盆站直时 `kHip.y + 0.025 = 0.885 m`，刚好等于大腿 `0.42` + 小腿 `0.40` + 鞋底偏移 `0.065`，站立时鞋底正好踩在 `y = 0` 地面上；跨座与走路时给骨盆叠一小段正弦上拱，单元测试以 0.01 步长扫描 `[0, 1]`，保证全程双脚不穿地。

---

### 2.3 开箱光照：为什么必须连 IBL 和阴影方向一起改

保温箱内壁贴的是高金属度保温袋铝膜（T023，`foil_metal ≈ 0.9`）。在 Cook-Torrance PBR 里，金属几乎没有漫反射，表面 80% 以上的亮度来自 **IBL 镜面环境贴图**。如果只把 `uSunColor` 乘系数，关盖时铝箔依然亮闪闪。

因此在 [src/box/box_scene.cpp](../../src/box/box_scene.cpp) 的 `setBoxLights` 和 `renderShadowMap` 里：
- **骑行时**（`m_settleLightOn == false`）：光照乘数严格为 `1.0`，完全不影响骑行看汤和其他场景；
- **下车未掀盖时**：在 `0.3 s` 内把总乘数从 `1.0` 平滑压到 `0.18`（同时乘进 `uSunColor`、`uFillColor`、`uAmbient*` 和 `ibl.diffuse / ibl.specular`），铝箔真正暗下去；
- **掀盖过程中**（`openFactor: 0 → 1`）：乘数从 `0.18` 升到 `1.35`（展示光），同时 `effectiveLightDir()` 把主光方向从箱口前沿（`-z` 低角度）扫向正上方，连带箱内阴影图一起扫过容器和汤面，形成「盖子掀开、外面的光照进箱子」的揭晓感。

---

### 2.4 确定性时间轴与 ImGui 矢量绘制

- **为什么结算动画在 `fixedUpdate` 里推进？** 因为 CSV 里记录了 `settle.open`（开合进度）以及结算后的 `score.*` / `run.*`。把状态机放在 120 Hz `fixedUpdate` 里用固定 `dt` 推进，保证 `--fps-cap 30` 和 `--fast` 跑出来的 CSV 逐字节完全一致。
- **Enter 反向动画怎么做到不改旧回放？** `run_three_short` 和 `delivery_next` 都在结算后按 `Enter` 切下一单。如果等 0.8 s 反向动画播完才切订单，后面所有物理步都会错位。我们利用「新订单本来就有 3 s 接单卡片（车被按住不动）」的特点：按下 `Enter` 时**立刻**切换订单状态机进入下一单 `Card`，同时在卡片前 0.8 s 播放合盖、缩回、上车动画，0.8 s 后再弹出接单卡片文字——视觉无缝，且 `run_three_short` 全部 137 个旧列与 T026 **0 处差异**。
- **小票里的星星与删除线**（[src/game/scenes/delivery.cpp](../../src/game/scenes/delivery.cpp) `drawSettleOverlay`）：中文字体在不同系统上对 `★/☆` 的字形粗细不一甚至可能缺字；直接用 `ImDrawList::AddTriangleFilled` + `AddPolyline` 画 10 顶点矢量五角星，任意分辨率下都锐利金黄。取消/拒收时记下基础配送费文字的 `GetItemRectMin/Max`，用 `AddLine` 划出一条红色删除线；窗口加上 `ImGuiWindowFlags_NoInputs` 防止吞掉 `Enter` / `R`。
- **评语独立随机子流**（[src/game/scoring.cpp](../../src/game/scoring.cpp) `pickReview`）：单独构造一个 `core::Pcg32`，用 `seed ^ (0x7027 << 32)` 和 `order * 100 + restarts` 初始化，不碰城市/订单主 PRNG，所以同一种子回放永远抽到同一条评语，且不会打乱后续订单路线。

---

## 3. 代码导读

推荐按数据流顺序阅读：

1. [src/game/scoring.h](../../src/game/scoring.h) & [src/game/scoring.cpp](../../src/game/scoring.cpp) —— 纯逻辑计分（`calcOrderScore` / `calcRunScore`）、评语 JSON 解析与兜底（`parseReviewsJson`）、固体/液体分组与独立随机子流（`pickReview`）
2. [src/ui/layout.h](../../src/ui/layout.h) & [src/ui/layout.cpp](../../src/ui/layout.cpp) —— `LayoutMode::Settle` 与 `computeSettleLayout` 矩形插值
3. [src/game/rider_rig.cpp](../../src/game/rider_rig.cpp) —— `poseSettle` 4 段互斥关键帧与 `emitSettle` 骨盆子树平移
4. [src/box/box_scene.cpp](../../src/box/box_scene.cpp) —— `hasSoakedSolid`（泡汤判定）、`setSettleLight` / `effectiveLightDir`（含 IBL 缩放与扫光）、`setSettleView`（推近俯视左偏与近壁淡出）
5. [src/game/scenes/ride_flat.cpp](../../src/game/scenes/ride_flat.cpp) —— `render` 单次渲染放大视口与隐藏手机/HUD、`drawRide` 结算相机平滑拉近、`drawPlayer` 拆盖与箱口内衬
6. [src/game/scenes/delivery.cpp](../../src/game/scenes/delivery.cpp) —— `tickSettle` 5 阶段状态机、`drawSettleOverlay`（矢量星 + 删除线 + 一局总结表）与 HUD 收尾
7. [tests/unit/test_scoring.cpp](../../tests/unit/test_scoring.cpp) —— 10 个用例（419 断言），覆盖全部计分边界、4 种称号、坏 JSON 兜底、布局插值和 101 点鞋底不穿地检查

---

## 4. 动手实验

| # | 改哪里 | 预期看到 | 说明了什么 |
|---|---|---|---|
| 1 | 运行时加 `--set settle.orbit_deg_s=18` 跑一单到结算 | 全窗口展示箱子时，视角绕着保温箱缓缓旋转欣赏洒汤惨状 | 展示相机和箱内物理完全解耦，旋转不影响任何 CSV 模拟列 |
| 2 | 在 F1 把 `settle.light_closed` 改成 `0.05`、`settle.light_open` 改成 `1.8` | 下车时箱内几乎全黑，掀盖瞬间铝箔和汤面猛地亮起 | 结算光照乘数同时作用于直射光和 IBL 环境光 |
| 3 | 在 F1 把 `settle.line_delay_s` 改成 `0` | 放大完成后整张小票瞬间一起出现，不再逐行弹出 | ImGui 立即模式每帧只按 `visLines` 决定画到第几行 |
| 4 | 在 [config/reviews.json](../../config/reviews.json) 的 `"good"` 列表里改写一句话，重开 `delivery` 送完第 1 单 | 小票里的顾客评价立即变成你改写的文字，无需重新编译 | 评语表数据驱动，启动时由 `nlohmann::json` 动态读取 |

做完后用 `git checkout -- config/reviews.json` 还原。

---

## 5. 取舍与踩坑

- **初版踩坑回顾**：接手检查初版截图时一次暴露出 4 个典型图形学/工程坑——① 写分段动画漏了 `else if` 导致后段覆盖前段；② 没核对坐标系旋转正负号（`Rx(π/2)` 变平伸）；③ 没考虑 ImGui 延迟到帧末才画导致旧面板盖住新 3D 视口；④ 忘了 `BoxScene` 默认处于骑行状态，把 `m_openFactor=0` 直接乘进光照把骑行画面搞黑。这再次印证了工作流里「**截图必须亲眼打开看**」的铁律。
- **Enter 反向动画叠在 3 s 卡片里**：不阻塞状态机切单，换来了 100% 不破坏历史回放的确定性（A7）。
- **暂未支持 CLI `--size WxH`（F002）**：小票按 `clamp(0.33W, 370, 520)` 与高度自适应字号设计，实拍为默认 `1600×900`，试玩时手动拉窗口尺寸即可看到自适应效果。

---

## 6. 自测题

1. 如果把 `setBoxLights` 里的 `ibl.diffuse *= mul; ibl.specular *= mul;` 删掉，只保留 `uSunColor *= mul`，开箱时铝箔内衬的明暗变化为什么会明显变弱？
   <details><summary>答案</summary>
   铝箔的金属度接近 0.9，几乎没有漫反射，绝大部分画面亮度来自 IBL 预滤波环境图的镜面反射；只缩放直射光时，环境反射依然保持 100% 亮度，所以关盖时暗不下去。
   </details>

2. 为什么不能在 `DeliveryScene::render` 里先调 `CityScene::render()` 再重画全屏箱子来覆盖手机面板？
   <details><summary>答案</summary>
   `CityScene::render()` 里提交的手机面板和车速表是 ImGui 绘制指令，ImGui 直到整个 `scene->render()` 返回后才由 `ImGui_ImplOpenGL3_RenderDrawData` 统一画到帧缓冲最上层。因此后画的 3D 箱子依然会被先提交的 ImGui 面板盖住，必须在放大时直接跳过提交那些旧 UI。
   </details>

3. `RiderRig::emitSettle` 为什么不直接修改 `m_rig` 节点的静态偏移 `Node::t`，而是用 `root * T(pelvisOffset)` 算一遍 `m_worldRider`？
   <details><summary>答案</summary>
   `RiderRig` 的节点几何是只读共享的（同时可能被 NPC 或重开复用）；用 `root * T(pelvisOffset)` 只对骑手子树施加平移，不污染节点静态数据，也无需修改 `gfx::hier::Rig` 接口，还能让电瓶车稳稳留在原位。
   </details>

4. 为什么结算小票的 ImGui 窗口必须加 `ImGuiWindowFlags_NoInputs`？
   <details><summary>答案</summary>
   防止小票窗口抢占焦点或截获键盘输入，确保玩家按 `Enter`（下一单）和 `R`（重来）总是畅通无阻地传给游戏逻辑。
   </details>

5. 为什么 `pickReview` 要用单独的 `Pcg32` 子流而不是直接向城市/订单主 PRNG 取数？
   <details><summary>答案</summary>
   主 PRNG 的输出取决于历史调用次数；用独立子流（由 `seed`、`order`、`restarts` 确定性初始化），评语抽选和路线/杂物/骑手群完全解耦，既保证同回放每次抽到同一条评语，又不会打乱后续订单生成。
   </details>

---

## 7. 延伸阅读

- [Learn OpenGL — Coordinate Systems](https://learnopengl.com/Getting-started/Coordinate-Systems) —— 复习从模型空间一路到 `glViewport` 的完整坐标变换链
- [Dear ImGui — ImDrawList 自定义矢量绘制](https://github.com/ocornut/imgui/blob/master/imgui.h) —— 搜索 `AddTriangleFilled` / `AddPolyline` 了解怎么在 UI 窗口里画自定义图标与删除线
- [Parent, *Computer Animation* Ch. 3 & Ch. 5](https://www.elsevier.com/books/computer-animation/parent/978-0-12-415842-9) —— 关键帧缓入缓出与层级骨骼变换

---

## 8. 问答

> 人在这里写疑问，模型下次开工时在下面回答。
