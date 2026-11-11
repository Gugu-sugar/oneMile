# T002 运行时基础设施：固定步长、回放、截图、热重载

| 项 | 值 |
|---|---|
| 状态 | 待办 |
| 周 | W1 |
| 依赖 | T001 |
| 需先审计划 | 是 |
| 预估 | 大（必要时拆成 T002a 命令行/截图/日志 和 T002b 回放/热重载） |
| 对应需求 | tech-spec §3、§8 |

## 目标
让模型能够自己验证结果：命令行指定场景、帧数、截图、CSV 日志、输入录制与回放；人能热改 shader 和调参。

## 范围
- 范围内：`src/core/`（time、input、replay、cli、log、tuning）、`src/gfx/shader.*`、`config/tuning.json`、`src/ui/debug_panels.*`、`tests/unit/` 框架（doctest）
- 范围外：任何游戏内容

## 验收标准
- [ ] A1 物理固定 120 Hz，与渲染帧率无关：限制到 30 fps 和 144 fps 时，同一回放的 CSV 完全一致（diff 结果）
- [ ] A2 `--record` 录下的输入用 `--replay` 回放，CSV 逐行一致
- [ ] A3 `--frames N --screenshot x.png` 在第 N 帧截图后退出，返回码为 0；`--hidden` 模式也能截图
- [ ] A4 修改 shader 文件后 1 秒内生效；编译失败时保留旧 shader 并打印错误，不崩溃
- [ ] A5 修改 tuning.json 后自动重载；F1 调参面板能拖动参数并写回文件
- [ ] A6 doctest 能跑，至少有 1 个示例测试，`ctest` 通过
- [ ] A7 CLAUDE.md 的「常用命令」更新为实际可用的命令

## 人工备注

---
## 模型理解

## 实施记录

## 检查记录

## 学习报告
