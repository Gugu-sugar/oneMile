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
| `$E --scene city [--seed N]` | T010 起：6 × 6 街区城市（种子默认 1），F2 切俯视调试视图（红色 = 被剔除的楼；T012 起黄 / 黑 / 青柱子 = 减速带 / 坑洼 / 井盖）。T011 起有碰撞，T012 起有路面高低和悬挂 |
| `$E --scene road_test` | T012 起：测试跑道。默认自动驾驶 10/20/30/40 km/h 四段（减速带、井盖、坑洼、上下人行道），每段复位箱子；tuning `road_test.auto` = 0 时自己骑 |
| `$E --scene delivery [--seed N]` | T013 起：一单闭环。接单卡片 3 秒 → 跟手机面板的箭头骑 → 进绿色光圈停稳 → 结算（R 重来这一单，Enter 下一单）。骑行画面左下角有车速和汤的余量条（所有骑行场景都有）；F2 俯视图里黄色长条是路线、绿色方块是目的地 |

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
| 城市（T010 起） | `city` | `city_ride`（沿中间大路往北骑，文件头 `"seed":1`，结束时还在骑） | `city.seed`、`city.buildings`；剔除统计在退出日志 `[INFO] city 剔除统计`；确定性：`--fps-cap 30` 和 `--fast` 的 CSV 必须相同 |
| 碰撞（T011 起） | `city` | `city_crash_40`、`city_crash_20`（沿中间大路往北正面撞北墙）、`city_push_walk`（撞楼 → 锁定 → 推车后退、转头 → 骑走） | `ride.crash`、`ride.scrape`、`ride.lock_s`、`ride.walking`、`ride.push_speed`、`city.max_pen_cm`（应为 0）、`box.az`（冲击脉冲）、`soup.fraction`、`fries.in_count` |
| 路面（T012 起） | `road_test` | `road_test_sweep`（自动驾驶跑完四段，约 15000 步；Release 约 9 秒） | 按 `road.stage` 和 `ride.z` 分段：`ride.feature`、`fries.in_count`、`fries.top_mm`、`soup.fraction`、`box.ay`、`ride.susp_*_cm`、`ride.air_*`。汇总表：`awk -f tests/replays/road_test_sweep.awk out/sweep.csv` |
| 路面（T012 起） | `city` | `city_bumps`（种子 4，往北全油门，压过一个井盖旁边和一条减速带） | `ride.feature`、`ride.pitch_deg`、`ride.heave_cm`、`ride.shelf_mm`、`box.ay`；确定性：30 FPS 和快进相同 |
| 减速带缺口（T014 起） | `city` | `city_bump_gap`（种子 7，往北直骑约 30 km/h，从 z = -56.6 那条减速带的缺口穿过）、`city_bump_hit`（种子 5，同样骑法正面压上两条：34 km/h 掉 15 根、29 km/h 掉光剩下的 5 根） | `ride.feature`（缺口里应全程为 0）、`fries.in_count`、`soup.fraction`；确定性：30 FPS 和快进相同 |
| 一单闭环（T013 起） | `delivery` | `delivery_full`（种子 1，送完第一单停在结算画面，约第 15306 步送达，用时 124.6 s）、`delivery_next`（送完后 Enter 接第二单，再 R 重开）、`delivery_restart`（卡片期间按 R、骑行中按 R）、`delivery_detour`（不听导航、一直往东骑） | `order.phase`（0 卡片 / 1 骑行 / 2 结算）、`order.time_s`、`order.limit_s`、`order.remain_m`、`order.in_ring`、`order.hold_s`、`order.integrity`、`nav.turn`（0 直行 / 1 左 / 2 右 / 3 掉头 / 4 目的地在这段路上）、`nav.turn_m`、`order.index`、`ride.restarts`；确定性：30 FPS 和快进相同 |
| 红绿灯（T015 起） | `city` | `city_light_wait`（种子 1，出生点前方 28 m 是红灯：慢骑、轻刹停在线前 5.2 m，约第 1486 步变绿后起步）、`city_light_run`（同一个灯，约 23 km/h 冲过去，第 647 步记一次闯红灯）、`city_light_pole`（推车把车头右转约 5° 后骑过去，第 1143 步撞上路口远侧右手的灯杆） | `traffic.ahead`（前方 120 m 内最近的有灯路口编号，−1 = 没有）、`traffic.color`（0 绿 / 1 黄 / 2 红）、`traffic.remain_s`、`traffic.stop_dist`（后轮着地点到停止线 m）、`traffic.red_run`（这一步闯了红灯）、`traffic.red_runs`（累计，R、Enter 不清零）；`ride.crash`；确定性：30 FPS 和快进相同。`city`、`delivery` 场景都有这些列，`city.traffic_lights` = 0 时没有灯 |
| 车流（T016 起） | `city`、`delivery` | `city_car_queue`（种子 1 出生点停 40 秒：后面的车开到身后约 2.7 m 停下排队）、`city_car_hit`（种子 1 一路加速，第 633 步约 40 km/h 闯红灯被横向的车撞上，滑出约 10.7 m）、`delivery_car_pass`（delivery 种子 2，在路缘一侧约 15 km/h 骑，被同方向的车超过） | `cars.count`、`cars.stopped`、`cars.nearest_m`（玩家车身中心到最近一辆车的碰撞盒）、`cars.hits`、`cars.hash`（确定性）、`cars.hit_id`、`ride.car_hit`（0 无 / 1 轻碰 / 2 撞车）、`ride.slide_speed`；确定性：30 FPS 和快进相同。`cars.enabled` = 0 时没有车，所有回放和 T015 逐字节相同；车开着时 `city_ride`、`city_crash_40`、`city_push_walk` 会被车撞（见 F022） |

> T014 起城市的减速带留了缺口、高 5.5 cm：`city_bumps`、`city_push_walk` 和 `delivery_full / next / detour` 的数字和 T013 不同（第一处不同都出现在压上减速带的那一刻），坑洼、井盖的位置不变。`delivery_full` 仍在第 15306 步送达，完好度 37% → 51%（汤 87%、薯条 15%）。
> T012 起 `city` 场景有路面：旧的四条城市回放（`city_ride`、`city_crash_*`、`city_push_walk`）在 `city.road_events` = 0 时旧列和 T011 逐字节相同；= 1（默认）时 `city_push_walk` 会骑上人行道，汤和薯条的数字和 T011 不同。

## 倾角模型（T003b 起）

`ride.lean_model` = 1 是倾角动力学（默认，A/D 是压车，会倒，会单脚撑地），= 0 是旧的倾角跟随。单元测试里旧模型的用例要显式设 `p.leanModel = 0`。不按 A/D 的回放两个模型结果相同。

## 种子（T010 起）

回放文件头可以写 `"seed":N`（可选）。回放时以文件头为准（命令行的 `--seed` 会被忽略并打 WARN），没写的旧回放用默认种子 1。录制时把当前种子写进文件头。截图俯视调试视图：临时把 `config/tuning.json` 里 `city.debug_view` 改成 1（先备份，测完 cmp 还原）。
