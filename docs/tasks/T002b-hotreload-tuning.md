# T002b 热重载与调参：着色器热重载、第一个着色器、tuning.json、F1 面板

| 项 | 值 |
|---|---|
| 状态 | 待办 |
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
- [ ] A4 修改 shader 文件后 1 秒内生效；编译失败时保留旧 shader 并打印错误，不崩溃
- [ ] A5 修改 tuning.json 后自动重载；F1 调参面板能拖动参数并写回文件；被面板改过的项标记 `_owner: "human"`
- [ ] A7 CLAUDE.md 同步更新

## 人工备注

---
## 模型理解

## 实施记录

## 检查记录

## 学习报告
