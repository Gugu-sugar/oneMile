# T008 溢出预警 + 湿痕 v0

| 项 | 值 |
|---|---|
| 状态 | 完成 |
| 周 | W2 |
| 依赖 | T006（高度场才知道液面离碗沿还有多远、汤从哪里洒出去） |
| 需先审计划 | 否 |
| 预估 | 中 |
| 对应需求 | design.md「界面」预警、「保温箱系统」湿痕；tech-spec §4.3、§4.4 |
| 相关决定与发现 | D012（画面布局）、D017（溢出限流）、D024（两个汤模型并存）、D026（溢出事件与子步） |

## 目标
- 液面接近碗沿时，保温箱一格的边框变红，提醒玩家放慢。
- 洒出的汤在箱底留下湿痕，只增不减，结算时看得到。

## 范围
- 范围内：预警阈值（tuning）和边框绘制；箱底湿度累积纹理（R16F FBO，按溢出位置 splat）和箱底着色
- 范围外：结算界面（W5）、PBR 材质（W4）

## 验收标准（草稿）
- [x] A1 预警：液面离碗沿 < 阈值时边框变红，离开后恢复（截图 + CSV 列）
- [x] A2 湿痕：急刹后箱底前方出现湿痕，左转后右侧出现；R 复位后清空（截图）
- [x] A3 湿痕只增不减（累积纹理统计量单调，CSV）
- [x] A4 🎮 人试玩：预警来得及反应，不烦人

## 人工备注

---
## 模型理解

**1. 复述目标**：对应 design.md「界面·预警」和「其他规则·湿痕」。液面接近碗沿时保温箱一格边框变红；洒出的汤落到箱底留下只增不减的湿痕（动态纹理是 design 的必做技术点）。

**2. 实现计划**
1. `src/box/soup_swe.{h,cpp}`：`rimGap` 增加「最小水深」参数，预警可以忽略挂在碗壁上的薄膜。
2. 新建 `src/box/stain.{h,cpp}`：纯 CPU 逻辑。`Stain` 算落点、累积 64² 统计网格、排队待画的斑点；`SpillWarning` 是带迟滞的预警状态机。
3. 新建 `src/box/stain_gl.{h,cpp}`：512² R16F 累积纹理 + FBO，把排队的斑点以加法混合画进去。
4. 新建着色器：`stain_splat.*`（高斯斑点）、`box_floor.frag`（箱底着色）、`warn_border.*`（红边框）。
5. `src/box/box_scene.{h,cpp}`：接线、tuning、CSV 列。
6. 新建 `tests/unit/test_stain.cpp` 和 `tests/replays/stain_*.txt`。

**3. 风险与默认假设**
- CSV 必须与帧率无关，不能读 GPU 纹理 → 统计量来自 CPU 上的低分辨率镜像网格，用同一组斑点累积；GPU 纹理和镜像的一致性用一次临时读回核对。
- 汤沿碗沿的「网格轴方向」流出，直接用会出现阶梯状的两瓣 → 落点按碗沿的径向方向算。
- 落点：从碗沿平抛，受 g_eff 影响（刹车时前飘）。默认不模拟汤沿碗外壁流下。
- 只有 v1（`soup.model` = 1，默认）有溢出事件；切到 v0 时不产生湿痕。
- 预警阈值是手感数值：模型给建议值，由人拍板。

**4. 自测方案**
- A1：`stain_brake_hold`（刹车中）与 `stain_brake`（松开后）对比截图，CSV 看 `warn.active`、`warn.gap_mm`。
- A2：`stain_brake`、`stain_left`、`stain_reset` 截图，CSV 看 `stain.cz_cm`、`stain.cx_cm`、`stain.volume_ml`。
- A3：CSV 检查 `stain.volume_ml`、`stain.wet_area_cm2`、`stain.peak_mm` 单调不减（复位段除外）；单元测试。
- A4：人试玩。

## 实施记录

- 新增 `box::Stain`（落点、64² 统计网格、待画队列）、`box::SpillWarning`（迟滞状态机）、`box::StainGL`（512² R16F 累积纹理）。
- 新增着色器 `stain_splat.*`、`box_floor.frag`、`warn_border.*`；`SoupSwe::rimGap` 增加最小水深参数，默认行为不变。
- CSV 新增 `warn.gap_mm`、`warn.active`、`warn.level`、`stain.volume_ml`、`stain.wet_area_cm2`、`stain.peak_mm`、`stain.cx_cm`、`stain.cz_cm`。
- tuning 新增 `warn.*`、`stain.*` 共 15 项，没有改动已有数值。
- 回放：`stain_brake`、`stain_brake_hold`、`stain_reset`（ride_flat，点动油门平稳起步后急刹）、`stain_left`（box_test）。box_test 的 S 力度不足以洒汤，所以刹车用骑行场景。
- 开工时怀疑碗壁薄膜抬高了读数。实测薄膜只影响 1–2 mm，`soup_bump` 末尾读数低是因为回放一直按着 W。过滤保留，作用很小。

**遗留**
- `soup.model` = 0（v0）没有溢出事件，不产生湿痕。
- 汤落到纸盒或薯条上没有建模，右侧湿痕会被纸盒盖住（F007）。
- 骑行场景的左转没有单独验证：倾角抵消了大部分横向分量，左转证据来自 box_test。

## 检查记录

> 2026-11-18 人试玩反馈「帧率超级低」：原因是汇报里让人启动了 Debug 版，见 F008。代码没有改动，改用 Release。

**A. 自动检查**
- Debug、Release 编译通过，项目代码没有新增警告。
- 单元测试全部通过，其中 `test_stain.cpp` 12 个用例、1232 条断言。
- 5 条回放退出码 0，没有 GL 错误和着色器错误。
- 确定性：`stain_brake` 在 `--fps-cap 30` 和 `--fast` 下 CSV 逐字节相同，Debug 与 Release 也相同。
- 回归：`soup_brake_hard`、`soup_brake_light`、`soup_bump` 的原有列与改动前逐字节相同。
- GPU 读回（临时插桩，已还原）：纹理总量 41.01 / 41.40 mL、1.76 / 1.77 mL、69.32 / 71.91 mL，相差 0.5%–3.6%。

**B. 验收对照**

| 项 | 结果 | 证据 |
|---|---|---|
| A1 | ✅ | `stain_brake`：第 1094 步亮起（gap 11.9 mm），第 1199 步解除（gap 29.1 mm），全程只亮一次。截图 `out/t008/stain_brake_hold.png`（红框）、`stain_brake.png`（恢复） |
| A2 | ✅ | 急刹后重心 z = −12.6 cm（前方）；左转后 x = +11.3 cm（右侧）；第 1680 步按 R 后体积、面积、峰值全部归零。截图 `stain_brake.png`、`stain_left_notray.png`（临时挪开纸盒）、`stain_reset.png` |
| A3 | ✅ | 4 条回放里 `stain.volume_ml`、`stain.wet_area_cm2`、`stain.peak_mm` 下降次数为 0（复位那一步除外）；`stain.volume_ml` 与汤的损失相等（41.40 mL） |
| A4 | ✅ | 人试玩后验收通过（2026-11-18）。数据：急刹时预警只比洒出早 0.067 秒，见下表 |

**预警阈值扫描**（迟滞 3 mm、最短 0.4 s）

| 阈值 mm | 急刹提前量 s | 满油门起步提前量 s | 轻刹回放亮灯时长 s（共 15 s） |
|---|---|---|---|
| 12（默认） | 0.067 | 0.142 | 3.5 |
| 15 | 0.075 | 0.158 | 5.7 |
| 18 | 0.083 | 0.183 | 7.3 |
| 22 | 0.100 | 0.217 | 8.2 |

平稳骑行时 gap 最小 26 mm，所以任何不超过 22 mm 的阈值都不会误报。

**C. 自评**
- 偏离 tech-spec：无。§4.3 补写了 CPU 统计网格和落点模型，§4.4 补写了迟滞。
- 性能（实时窗口，显示器 160 Hz）：Release 全程稳定 160 FPS，每个物理步约 0.5 ms。Debug 平均约 100 FPS，猛骑时最低 13 FPS（F008）。湿痕和预警在 Debug 下每步平均不到 0.5 ms，不是瓶颈。

## 学习报告

[L011 会越画越多的纹理](../learn/L011-T008-stain-dynamic-texture.md)
