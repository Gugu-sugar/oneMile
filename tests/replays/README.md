# 场景与回放清单

> 做哪个模块的自测，就查哪一节。通用命令、退出码和回放规则见根目录 `CLAUDE.md`。

运行模板（在 bash 中、项目根目录下执行）：

```bash
E=./build/Debug/delivery.exe
$E --scene <场景> --replay tests/replays/<回放>.txt --fast --hidden --log out/<名字>.csv
```

## 手动进入场景

| 命令 | 内容 |
|---|---|
| `$E --scene ride_flat` | T003 起：平地骑方块车（W/S/空格/A/D，R 复位） |
| `$E --scene box_test` | T004 起：只有箱子，键盘直接推（W/S 前后、A/D 左右、空格 颠一次：先顶起再失重，T006 起） |
| `$E --playtest` | T009 起：试玩模式（`playtest` 场景，隐藏调试面板，禁用 F1，自动录制到 `out/playtest_<时间>.txt`） |

## 回放

| 模块 | 场景 | 回放 | 看什么 |
|---|---|---|---|
| 基础设施 | `sandbox` | `sandbox_drive` | 主力自测和确定性检查 |
| 车辆 | `ride_flat` | `ride_accel`、`ride_brake`、`ride_turn` | 车辆回放 |
| 倾角（T003b 起） | `ride_flat` | `ride_lean_foot` | 倾角动力学：`ride.lean_deg`、`ride.foot`、`box.geff_x` |
| 倾角（T003b 起） | `ride_flat` | `ride_lean_low`、`ride_lean_release` | 拽回；高速松手回正 |
| 箱子（T004 起） | `box_test` | `box_test_keys` | `box.geff_*` |
| 汤（T005 起） | `ride_flat` | `soup_brake_hard`、`soup_brake_light` | `soup.fraction` |
| 汤的颠簸（T006 起） | `box_test` | `soup_bump`，对照 `soup_bump_ref` | 波纹 `soup.ripple_mm`，离碗沿多远 `soup.rim_gap_mm` |
| 薯条（T007 起） | `box_test` | `fries_jolt`、`fries_rest`、`fries_jolt_vertical` | Tab 猛颠，`fries.in_count`、`fries.ke_mj` |
| 预警和湿痕（T008 起） | `ride_flat` | `stain_brake`、`stain_brake_hold`（结束时红框亮着）、`stain_reset` | `warn.active`、`warn.gap_mm`、`stain.volume_ml`、`stain.cz_cm` |
| 湿痕（T008 起） | `box_test` | `stain_left` | `stain.cx_cm`（右侧湿痕会被纸盒挡住，看 CSV） |
| 试玩计分（T009 起） | `playtest` | `playtest_rounds`（完成一局、未完成一局、第三局原地不动） | `playtest.round`、`playtest.time_s`、`playtest.distance_m`、`playtest.finished`、`playtest.archived` |

## 倾角模型（T003b 起）

`ride.lean_model` = 1 是倾角动力学（默认，A/D 是压车，会倒，会单脚撑地），= 0 是旧的倾角跟随。单元测试里旧模型的用例要显式设 `p.leanModel = 0`。不按 A/D 的回放两个模型结果相同。
