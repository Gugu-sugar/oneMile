# T002b 热重载与调参：着色器热重载、第一个着色器、tuning.json、F1 面板

| 项 | 值 |
|---|---|
| 状态 | 完成 |
| 周 | W1 |
| 依赖 | T002a |
| 需先审计划 | 否（计划已在拆分前随 T002 一起批准，D009） |
| 预估 | 中 |
| 对应需求 | tech-spec §3 |

> 由原 T002 拆分而来（D009）。实现计划见 [T002a 卡片](T002a-time-replay.md) 的「实现计划（T002b）」一节。

## 目标
人能热改着色器和参数、边玩边调；写出项目的第一个着色器。

## 范围
- 范围内：`src/gfx/shader.*`、`shaders/sky.*`、`src/core/tuning.*`、`config/tuning.json`、`src/ui/debug_panels.*`、把 sandbox 的常数迁到 tuning、`tests/unit/` 里增加对应测试
- 范围外：任何游戏内容

## 验收标准
- [x] A4 修改 shader 文件后 1 秒内生效；编译失败时保留旧 shader 并打印错误，不崩溃
- [x] A5 修改 tuning.json 后自动重载；F1 调参面板能拖动参数并写回文件；被面板改过的项标记 `_owner: "human"`
- [x] A7 CLAUDE.md 同步更新

## 人工备注

---
## 模型理解
**复述目标**：写出项目的第一个着色器，并让它可以热改；把所有「手感数值」从代码里搬到 `config/tuning.json`，人在 F1 面板里拖动滑条就能调，保存后标记为人拍板的数值。这是 design.md「调参以此为准」和 CLAUDE.md「人调过的数值模型不能动」的落地。

**实现计划**（细化 T002a 卡片里的「实现计划（T002b）」）
1. `core/paths`：`projectPath("shaders/sky.frag")`，根目录由 app 设置（默认 PROJECT_ROOT，可用 `--root` 覆盖）。
2. `gfx/shader`：`load(vert, frag)` → 编译、链接，保存 program 和两个文件的修改时间；全局登记所有 Shader，app 每 0.5 秒调用 `Shader::pollAll()` 检查。失败时打印 `[SHADER ERROR] 文件:行: 信息`（把 NVIDIA 的 `0(12) : error` 格式转换成文件名加行号），继续使用旧 program。热重载成功时打印检测延迟。uniform 位置按名字缓存。
3. `shaders/sky.vert/.frag`：全屏三角形（用 `gl_VertexID` 生成顶点，不需要顶点缓冲，但 core profile 要求绑定一个空 VAO）+ 地平线到天顶的渐变 + 轻微暗角。颜色由 uniform 从 tuning 传入。sandbox 的背景改用它。
4. **GL 资源懒加载**：sandbox 第一次 `render` 时才加载着色器。单元测试只调用 `fixedUpdate`，没有 GL 上下文也能跑。场景的创建挪到窗口创建之后。
5. `core/tuning`：
   - 两级键名 `组.名`，类型为 float 或 color（vec3）。
   - `def()` 登记参数（值以文件为准；min、max、说明以代码为准；文件里没有就补上，然后自动保存）。
   - `f()` / `color()` 读取。
   - `pollReload()` 检查修改时间；JSON 坏了就报错，并保留旧值。
   - `save()` 保存时把面板改过的项标记为 `_owner: "human"`。
   - `hash()` 对全部取值做 FNV-1a 哈希，写进回放文件头；回放时哈希不一致就警告。
6. `ui/debug_panels`：按 F1 开关。按组折叠，float 用滑条、color 用取色器，悬停显示说明，人拍板的项标 `[人]`；按钮：保存、从文件重载；录制或回放中会提示改参数的后果。
7. sandbox 的 6 个常数迁到 `sandbox.*`；默认值保持不变，所以基准回放的 CSV 应该和 T002a 的基线**逐字节一致**，用来做回归检查。
8. 单元测试：tuning 的定义、读取、序列化往返、坏 JSON 保留旧值、`_owner` 保留、哈希稳定；着色器日志行号转换。

**风险与假设**
- 着色器编译失败时，NVIDIA 的 debug 回调可能报一条 ERROR，让退出码变成 2。如果出现，就把「编译期报错」从意外错误里排除（它已经由 `[SHADER ERROR]` 报告过了）。
- tuning 改动会影响模拟结果：中途改参数，回放会不一致，所以面板上要提示。
- **假设**：调参面板只调「模拟和画面的数值」，不调按键映射之类的东西。

**自测方案**：A4 在程序运行中用脚本改 `sky.frag`，用截图和日志里的延迟验证；再写一个语法错误进去，验证不崩溃、保留旧画面。A5 在运行中改 json 并看 CSV 的变化；面板的拖动和保存要 🎮 人确认，保存时的标记逻辑由单元测试覆盖。最后回归 A1 基线。

## 实施记录
- `core/paths`：项目根目录与 `projectPath()`。
- `gfx/shader`：编译、链接、uniform 位置缓存；全局登记 + `pollAll` 每 0.5 秒检查修改时间；失败时保留旧 program，打印 `[SHADER ERROR] 文件:行:`（`formatShaderLog` 同时兼容 NVIDIA 和 AMD 格式）；重载成功时打印「保存后 x s 生效」；HUD 显示编译失败次数。
- `shaders/sky.vert/.frag`：用 `gl_VertexID` 生成全屏三角形 + smoothstep 渐变 + 暗角，颜色来自 tuning。
- `core/tuning`：两级 JSON，float/color 两种类型；`def`/`defColor`/`f`/`color`；值以文件为准、元数据以代码为准；`pollReload` 每 0.5 秒检查；坏 JSON 保留旧值；`save` 把面板改过的项标记为 `_owner: human`；FNV-1a 哈希。用 `ordered_json` 加 `std::map`，保证文件里的顺序稳定。
- `ui/debug_panels`：F1 面板，用 double 滑条（避免 float 往返误差）、取色器、悬停说明、`[人]` 标记、保存/重载按钮、录制或回放时显示警告。
- `core/app`：启动时先加载 tuning 再创建场景，补写新参数，回放和录制的文件头带上 tuning 哈希（不一致时警告）；每帧热重载检查；退出前先释放场景（GL 资源）再销毁窗口。
- `game/scenes/sandbox`：6 个常数迁到 `sandbox.*`，背景 3 个参数放在 `sky.*`；着色器和 VAO 懒加载。
- `config/tuning.json`：首次运行时自动生成（9 个参数，全部为默认值，没有 human 标记）。
- 测试：新增 `tests/unit/test_tuning_shader.cpp`（4 个用例）。

## 检查记录
- **编译**：Debug 和 Release 都是 0 警告；doctest 13 个用例、1085 条断言全部通过；ctest 通过。
- **回归**：sandbox 迁到 tuning 后，基准回放的 CSV 与 T002a 基线 `out/a1_fps30.csv` **逐字节一致**（Debug 和 Release 都是）。说明默认值迁移没有改变任何数值。
- **A4 ✅** 程序在 hidden 模式下实时运行 8 秒，期间用 bash 修改 `sky.frag`：
  - t=2 s 改成暖色 → 日志显示 `着色器已重载：shaders/sky.frag（保存后 0.14 s 生效）`；
  - t=4.5 s 写入 `smoothstepp` → 日志显示 `[SHADER ERROR] ... shaders/sky.frag:14: error C1503: undefined variable "smoothstepp"` 和「继续使用旧版本」；
  - 最后的截图 `out/a4_after.png` 我亲眼看过：仍然是暖色版本，HUD 显示「着色器编译失败 1 次」，进程正常退出，退出码 0（编译失败没有触发 GL debug 的 ERROR）。
- **A5 ✅**（自动重载由模型测；面板由人确认）
  - 回放「一直按 W」的同时，t=3 s 把 `sandbox.accel` 从 3.0 改成 6.0 → 日志显示 `tuning 已重载`，从 CSV 反推的加速度在约第 360 步从 3.00 跳到 6.00；
  - t=5 s 把 JSON 写坏 → `[TUNING ERROR] 解析失败，继续使用旧值`，加速度保持 6.00；
  - 回放文件头的哈希检查：把录制文件里的哈希篡改后回放，出现预期的 `[WARN]`；
  - 面板拖动、保存和 `_owner` 标记：人于 2026-11-11 实际操作，保存后 sandbox.accel/brake/drag、sky.horizon/vignette 五项带上 `"_owner": "human"`，验收通过。
- **A7 ✅** CLAUDE.md 已同步。
- **学习报告里的实验**：实验 1（vUv 可视化）和实验 3（三角形缩小）我实际跑过并截图检查，结果与报告描述一致。
- 测试中临时修改过的 `sky.frag` 和 `tuning.json` 都已还原（用 cmp 确认）。

**自评**
- 偏离计划：无。风险「编译失败让退出码变成 2」实际没有发生，没有做特殊处理。
- 技术债：`Shader::pollAll` 和 `Tuning::pollReload` 的节流用的是函数内的 static 变量，只适合「全局只有一个实例」的用法。目前确实只有一个，以后需要时再改。
- 性能：每 0.5 秒对每个着色器做 2 次 stat 系统调用，开销可以忽略。

## 学习报告
- [L003 第一个着色器：课上的流水线，哪几段归我们写](../learn/L003-T002b-first-shader.md)
