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
| `$E --scene city [--seed N]` | T010 起：6 × 6 街区城市（种子默认 1），F2 切俯视调试视图（红色 = 被剔除的楼；T012 起黄 / 黑 / 青柱子 = 减速带 / 坑洼 / 井盖）。T011 起有碰撞，T012 起有路面高低和悬挂。T017 起路缘有占道杂物，俯视图里每组盖一块标记：黄 = 一排单车、红 = 施工区、紫 = 路边摊、绿 = 垃圾点、棕 = 纸箱堆；启动日志 `[INFO] city 杂物` 两行给出组数和每种的件数 |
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
| 飞溅粒子（T022 起） | `ride_flat`、`box_test` | `stain_brake`（第 1105–1144 步：57 团液团 + 368 颗溅起的液滴，同时最多 270 颗）、`soup_brake_hard` | `splash.alive`（空中颗数）、`splash.spawned`（累计，液团 + 溅起的液滴）、`splash.air_ml`、`splash.landed_ml`、`splash.tray_ml`（落进纸盒）、`splash.fallback_ml`（粒子满了退回解析落点）；账本：洒出量 = 扇区里攒着的 + air + landed + tray + fallback。退出日志有一行「飞溅粒子统计」（液团、液滴各多少，模拟耗时）。D084 起湿痕由落地的液团、液滴画：洒了汤的回放 `stain.*` 和 T020 不同，其余列逐字节相同；`--set splash.enabled=0` 时全部旧列和 T020 逐字节相同 |
| 箱内材质（T023 起） | `ride_flat` | 不需要新回放：只改画法。静止截图 `--steps 240 --screenshot`，洒汤截图用 `stain_brake --steps 1124`；`--set boxmat.source=1` 换 CC0 素材、`--set boxmat.enabled=0` 退回纯色、`--set boxmat.foil_style=0` 退回第一版揉皱铝箔；正俯视箱底看铝膜花纹 `--set boxview.fov=15 --set boxview.cam_pitch=89`；看细节可以临时拉近相机 `--set boxview.fov=16 --set boxview.cam_pitch=50` | 截图（Read 亲眼看）。`boxmat.*` 任何取值下 45 条回放的 CSV 都和 T022 逐字节相同；日志有「箱内材质：程序化贴图……生成 + 上传 … ms」，切到 CC0 时有「读入 CC0 贴图 …」，缺文件时一行 WARN、退回程序化 |
| 箱内容器（T024 起） | `ride_flat`、`city`、`road_test` | 不需要新回放。`--set box.layout=0` 时 45 条回放和 T023 逐字节相同（**回归时带上**）；默认 `box.layout=1` 时只有 `fries.*`、`stain.*`、`splash.*` 和由薯条完好度算出的 `order.integrity`（delivery_full / next）会变。掉薯条看 `city_bumps`、`road_test_sweep`、`city_clutter_bikes`、`delivery_full`（D092：两层插成一簇 + 斜插一把，开局默认 62 根；过减速带掉 25–40 根，`stain_brake` 急刹掉 2 根；`--set cont.bucket_yaw_deg=0` 低口朝车头时过减速带整桶颠出去）。桶的特写：`--set boxview.fov=11 --set boxview.cam_pitch=35 --set cont.bucket_x=0 --set cont.bucket_z=0.135 --set cont.bucket_yaw_deg=150 --set boxview.near_wall_alpha=0` | `fries.in_count`（桶的截面里有几根；开局根数 = in_count ÷ fraction）、`splash.tray_ml`（T024 起是「被容器接住的」：落进桶里、落到盖子或盘子上）；截图看桶形、条纹、桶沿厚度 |
| 湿痕（T008 起） | `box_test` | `stain_left` | `stain.cx_cm`（右侧湿痕会被纸盒挡住，看 CSV） |
| 箱底的汤会流（T025 起） | `ride_flat` | `stain_slosh`（照 `stain_brake` 急刹洒汤 → 停 1 s → 全油门 3 s → 边加速边左转 1.5 s → 松开滑行 3 s）；`stain_brake` 也看得到汤冲到前壁。**旧回放回归时带 `--set stain.flow=0`**：45 条和 T024 逐字节相同；默认 `stain.flow=1` 时只有 `stain.*` 会变（多 4 列） | `stain.cz_cm`（急刹后约 −12.6 cm、加速后约 +11.9 cm）、`stain.cx_cm`（左转后约 +6 cm）、`stain.mobile_ml`（还能流的体积）、`stain.speed_mm_s` / `stain.max_speed_mm_s`、`stain.substeps`、`stain.peak_mm`（现在最厚处，不再只增不减）、`stain.wet_area_cm2`（湿过的面积，只增不减）；退出日志「箱底液膜统计」一行（格数、湿面积、体积、每步耗时、平均小步数）；俯视截图 `--set boxview.fov=26 --set boxview.cam_pitch=80 --set layout.right_frac=0.6 --set layout.phone_frac=0.1 --playtest`；确定性：30 FPS 和快进相同 |
| 试玩计分（T009 起） | `playtest` | `playtest_rounds`（完成一局、未完成一局、第三局原地不动） | `playtest.round`、`playtest.time_s`、`playtest.distance_m`、`playtest.finished`、`playtest.archived` |
| 城市（T010 起） | `city` | `city_ride`（沿中间大路往北骑，文件头 `"seed":1`，结束时还在骑） | `city.seed`、`city.buildings`；剔除统计在退出日志 `[INFO] city 剔除统计`；确定性：`--fps-cap 30` 和 `--fast` 的 CSV 必须相同 |
| 碰撞（T011 起） | `city` | `city_crash_40`、`city_crash_20`（沿中间大路往北正面撞北墙；`city_crash_20` 回归时带 `--set swarm.enabled=0`，D075）、`city_push_walk`（撞楼 → 锁定 → 推车后退、转头 → 骑走） | `ride.crash`、`ride.scrape`、`ride.lock_s`、`ride.walking`、`ride.push_speed`、`city.max_pen_cm`（应为 0）、`box.az`（冲击脉冲）、`soup.fraction`、`fries.in_count` |
| 路面（T012 起） | `road_test` | `road_test_sweep`（自动驾驶跑完四段，约 15000 步；Release 约 9 秒） | 按 `road.stage` 和 `ride.z` 分段：`ride.feature`、`fries.in_count`、`fries.top_mm`、`soup.fraction`、`box.ay`、`ride.susp_*_cm`、`ride.air_*`。汇总表：`awk -f tests/replays/road_test_sweep.awk out/sweep.csv` |
| 路面（T012 起） | `city` | `city_bumps`（种子 4，往北全油门，压过一个井盖旁边和一条减速带） | `ride.feature`、`ride.pitch_deg`、`ride.heave_cm`、`ride.shelf_mm`、`box.ay`；确定性：30 FPS 和快进相同 |
| 减速带缺口（T014 起） | `city` | `city_bump_gap`（种子 7，往北直骑约 30 km/h，从 z = -56.6 那条减速带的缺口穿过）、`city_bump_hit`（种子 5，同样骑法正面压上两条：34 km/h 掉 15 根、29 km/h 掉光剩下的 5 根） | `ride.feature`（缺口里应全程为 0）、`fries.in_count`、`soup.fraction`；确定性：30 FPS 和快进相同 |
| 一单闭环（T013 起） | `delivery` | `delivery_full`（种子 1，送完第一单停在结算画面，约第 15306 步送达，用时 124.6 s）、`delivery_next`（送完后 Enter 接第二单，再 R 重开）、`delivery_restart`（卡片期间按 R、骑行中按 R）、`delivery_detour`（不听导航、一直往东骑）。`delivery_full / next / detour` 回归时带 `--set swarm.enabled=0`（D075：开着骑手群会在无灯路口撞上骑手） | `order.phase`（0 卡片 / 1 骑行 / 2 结算）、`order.time_s`、`order.limit_s`、`order.remain_m`、`order.in_ring`、`order.hold_s`、`order.integrity`、`nav.turn`（0 直行 / 1 左 / 2 右 / 3 掉头 / 4 目的地在这段路上）、`nav.turn_m`、`order.index`、`ride.restarts`；确定性：30 FPS 和快进相同 |
| 一局三单（T026 起） | `delivery` | 都是种子 5，**都要带 `--set order.dist_min=50 --set order.dist_max=60 --set swarm.enabled=0 --set cars.enabled=0`**（每单路线缩到 50–60 m）。`run_three_short`（第 1 单直行送达；第 2 单推车掉头、到 (−220, −110) 路口推车左转、超时送达；第 3 单推车掉头、到路口推车对准目的地、超时送达，一局结束；第 7400 步 Enter 开新一局回到第 1 单。第 1 单在 (−220, −110) 闯了一次红灯，那里没有交警，罚款不加）、`run_police_fine`（再带 `--set run.police_1=1`：交警挑在第 1 单路线上的 (−220, −110)，第 880 步约 40 km/h 闯红灯 → 罚款 1 次、红底提示 2 秒，之后送达）、`run_cancel`（再带 `--set order.cancel_s=5`：一直不动，第 2600 步订单取消；Enter 接第 2 单，薯条和可乐照样拿走）、`run_restart`（第 1 单送达，第 2 单掉头后急加速、急刹把汤洒到 0.38，第 3060 步 R：箱子还原到第 2 单开始时，汤回到 0.956、薯条和可乐仍然不在）。**旧回放：5 条 `delivery_*` 回归时再带 `--set run.enabled=0`**（关掉一局的流程，和 T025 逐字节相同）；其余 41 条不受影响 | `run.order`（1–3）、`run.items`（箱里还剩的，位掩码：薯条 1、汤 2、可乐 4、煎饺 8、酸辣粉 16；满箱 31 → 26 → 16）、`run.phase`（0 订单中 / 1 一局结束）、`order.canceled`、`police.count`（本单交警路口数）、`police.fines`（本单罚款次数）、`police.near_m`（沿路线到最近的交警路口，没有 −1）、`food.cola` / `food.dumpling` / `food.tub`（剩余比例；拿走后冻结在拿走那一刻）、`food.leak_ml`（有盖液体累计漏出）；`soup.fraction`、`fries.fraction` 拿走后也冻结。日志每单一行「一局第 n / 3 单难度：时限系数、杂物倍数、骑手群概率、冷却、加人、交警路口数」、一行「交警路口 n 个：……」、结算一行「一局第 n 单送达 / 取消……」；罚款一行「交警路口闯红灯：罚款」。确定性：4 条都是 30 FPS 和快进相同 |
| 结算界面（T027 起） | `delivery` | 复用 `run_three_short`（三单结束：总收入 39.0 元、平均 4.3 星、称号「端水大师」）并新增 `run_spill_all`（种子 5，同样带 `--set order.dist_min=50 --set order.dist_max=60 --set swarm.enabled=0 --set cars.enabled=0`，默认 `box.layout=1`、`stain.flow=1`）：第 1 单撞墙把汤洒出 94 mL、薯条掉 14 根进湿区触发 `soak`（泡汤）；第 2 单再撞墙完好度降到 28%（汤 17% + 煎饺 40%）触发 `reject`（顾客拒收，收入 0 元、1 星、基础费划掉） | 新增 6 列：`score.income`（本单收入，结算前 −1）、`score.stars`（1–5，结算前 −1）、`score.review`（评语档位 × 100 + 条目号，结算前 −1）、`run.total`（一局累计收入，结算第一单后实时更新）、`run.title`（0 金牌骑手 / 1 端水大师 / 2 人形洒水车 / 3 普通骑手，一局结束前 −1）、`settle.open`（箱盖开合程度 0..1）。所有旧模拟列与 T026 逐字节相同；确定性：30 FPS 和快进逐字节相同 |
| 红绿灯（T015 起） | `city` | `city_light_wait`（种子 1，出生点前方 28 m 是红灯：慢骑、轻刹停在线前 5.2 m，约第 1486 步变绿后起步）、`city_light_run`（同一个灯，约 23 km/h 冲过去，第 647 步记一次闯红灯）、`city_light_pole`（推车把车头右转约 5° 后骑过去，第 1143 步撞上路口远侧右手的灯杆） | `traffic.ahead`（前方 120 m 内最近的有灯路口编号，−1 = 没有）、`traffic.color`（0 绿 / 1 黄 / 2 红）、`traffic.remain_s`、`traffic.stop_dist`（后轮着地点到停止线 m）、`traffic.red_run`（这一步闯了红灯）、`traffic.red_runs`（累计，R、Enter 不清零）；`ride.crash`；确定性：30 FPS 和快进相同。`city`、`delivery` 场景都有这些列，`city.traffic_lights` = 0 时没有灯 |
| 车流（T016 起） | `city`、`delivery` | `city_car_queue`（种子 1 出生点停 40 秒：后面的车开到身后约 2.7 m 停下排队）、`city_car_hit`（种子 1 一路加速，第 633 步约 40 km/h 闯红灯被横向的车撞上，滑出约 10.7 m）、`delivery_car_pass`（delivery 种子 2，在路缘一侧约 15 km/h 骑，被同方向的车超过） | `cars.count`、`cars.stopped`、`cars.nearest_m`（玩家车身中心到最近一辆车的碰撞盒）、`cars.hits`、`cars.hash`（确定性）、`cars.hit_id`、`ride.car_hit`（0 无 / 1 轻碰 / 2 撞车）、`ride.slide_speed`；确定性：30 FPS 和快进相同。`cars.enabled` = 0 时没有车，所有回放和 T015 逐字节相同；车开着时 `city_ride`、`city_crash_40`、`city_push_walk` 会被车撞（F022），回归它们时带 `--set cars.enabled=0`（D063），和 T015 逐字节相同 |
| 占道杂物（T017 起） | `city` | 都是种子 1，**都要带 `--set cars.enabled=0`**（车开着时路口和逆行车道上会被车撞，测不到杂物）；barrier、light、push、squeeze 回归时还要带 `--set swarm.enabled=0`（D075：开着骑手群会在第 3358 步撞上骑手）。D068 起小路上的单车排、施工区、纸箱堆在路中间；D069 小路密度 1.2 → 2.0 组 / 段，全城杂物换了位置，5 条全部重录。`city_clutter_barrier`（掉头往南、在 (−3.5, 106.5) 路口左转往东，约 29 km/h 正面撞上小路中间施工区 G33 西头的围挡 #166：第 4391 步撞车 \|Δv\| 2.30，锁 3 秒，围挡滑出 4.77 m，等于 v²/2a）、`city_clutter_bikes`（掉头往南、在 (−3.5, 36.5) 路口右转约 93° 往西，约 18 km/h 撞上路中间那两辆单车：第 2690 步轻碰 #134，带动旁边那辆）、`city_clutter_light`（往西擦过南侧路缘的垃圾点 G32：垃圾袋 #159、#157，垃圾桶 #156；再往南到 x = −76.5 那条小路中间的纸箱堆旁，推车转 90°、往后推 1.2 m，急刹着横撞纸箱 #270，都是轻碰；#270 滑出 0.16 m，和 v²/2a 相同）、`city_clutter_squeeze`（在 (−3.5, 106.5) 路口左转往东，约 18 km/h 从施工区 G33 北侧 2.7 m 的通路骑过去，离围挡 0.83 m、离路缘 1.19 m，撞杂物 0 次）、`city_clutter_push`（接 squeeze，过了施工区掉头，约 6.5 km/h 点油门顶着施工区东头的两个雪糕筒走，车速平稳，停在围挡前） | `ride.clutter_hit`（0 无 / 1 轻碰 / 2 撞车）、`clutter.hit_id`、`clutter.dv`（玩家的 \|Δv\|）、`clutter.hits`、`clutter.awake`（在动的件数）、`clutter.moved`（离开原位 > 0.5 m 的件数）、`clutter.max_pen_cm`（杂物嵌进楼、墙的最大深度，应为 0）、`clutter.hash`（确定性）、`clutter.count`；日志里每次碰撞一行 `[INFO] 第 N 步碰到/撞上杂物`，被撞的那件停下时一行「滑了多远、只按摩擦算 v²/2a」。确定性：30 FPS 和快进相同。`clutter.enabled` = 0 时没有杂物，所有旧回放和 T016 逐字节相同；杂物开着时 38 条旧回放也逐字节相同（都没碰到杂物）。delivery 里每单开始时重新摆一遍杂物，只避开这一单的起点和目的地（D067），所以和 city 同种子几乎一样 |
| 骑手群（T018 起） | `city` | 都是种子 3（文件头），**都要带 `--set swarm.prob=1 --set swarm.cooldown_s=0 --set cars.enabled=0`**（默认概率 0.35 不一定掷中；冷却会挡掉后面的群；车开着时会被车挡）。从出生点沿竖向大路往北全油门。D074 以后每个路口都掷骰：第 893 步第二个路口玩家这边红灯，出一群按灯横穿的（2 人 1 列，横路是小路）。`city_swarm_hit`（第 900 步急刹 0.5 s 后滑行，闯红灯进路口，第 1461 步撞上横穿的骑手：撞车、锁 3 秒，滑 4.666 m = 7.48² / 12）、`city_swarm_brake`（不刹，40 km/h 闯过第二个路口，骑手晚到、擦肩最近约 6 m；D076 起第 1649 步还会在一个无灯路口出一群（3 人 1 列从右来，擦肩最近 5.1 m，以前这个路口路线检查过不了）；第 2513 步第三个路口出一群闯红灯的，6 人 2 列从右边来，第 2880 步刹车停住，骑手群过去，第 2513 步以后最近 14.4 m） | `swarm.riders`、`swarm.events`（出了几群）、`swarm.rolls`（掷了几次骰）、`swarm.trigger`（最近一次掷骰结果：0 无、1 出了、2 关着、3 没掷中、4 冷却、5 太慢、6 不是绿灯（D074 以后不再出现）、7 角度、8 灯不够、9 没路）、`swarm.nearest_m`（玩家车身中心到最近骑手碰撞盒，没有骑手 −1）、`swarm.hits`、`ride.rider_hit`（0 无 / 1 轻碰 / 2 撞车）、`swarm.hash`（确定性）、`ride.lock_s`、`ride.slide_speed`；日志里出群一行 `[INFO] 第 N 步骑手群 #…（闯红灯 / 按灯横穿 / 无灯路口）`、撞上一行 `撞上骑手` / `碰到骑手`。确定性：30 FPS 和快进相同。`swarm.enabled` = 0 时一个骑手都没有，43 条旧回放和 T017 逐字节相同；骑手群开着时（默认概率 0.35，D075）city、delivery 的旧回放有 12 条会出群，其中 8 条撞上骑手、结果和 T017 不同：`city_clutter_barrier / light / push / squeeze`、`city_crash_20`、`delivery_full / next / detour`，**这 8 条回归时带 `--set swarm.enabled=0`**（和 `cars.enabled=0` 一样）；另外 4 条（`city_ride`、`city_bumps`、`city_crash_40`、`delivery_restart`）出了群但没碰上，旧列不变。截图不想要调试面板时加 `--playtest`（和 `--scene`、`--replay` 一起用时只隐藏面板） |

> T014 起城市的减速带留了缺口、高 5.5 cm：`city_bumps`、`city_push_walk` 和 `delivery_full / next / detour` 的数字和 T013 不同（第一处不同都出现在压上减速带的那一刻），坑洼、井盖的位置不变。`delivery_full` 仍在第 15306 步送达，完好度 37% → 51%（汤 87%、薯条 15%）。
> T012 起 `city` 场景有路面：旧的四条城市回放（`city_ride`、`city_crash_*`、`city_push_walk`）在 `city.road_events` = 0 时旧列和 T011 逐字节相同；= 1（默认）时 `city_push_walk` 会骑上人行道，汤和薯条的数字和 T011 不同。

## 倾角模型（T003b 起）

`ride.lean_model` = 1 是倾角动力学（默认，A/D 是压车，会倒，会单脚撑地），= 0 是旧的倾角跟随。单元测试里旧模型的用例要显式设 `p.leanModel = 0`。不按 A/D 的回放两个模型结果相同。

## 种子（T010 起）

回放文件头可以写 `"seed":N`（可选）。回放时以文件头为准（命令行的 `--seed` 会被忽略并打 WARN），没写的旧回放用默认种子 1。录制时把当前种子写进文件头。截图俯视调试视图：临时把 `config/tuning.json` 里 `city.debug_view` 改成 1（先备份，测完 cmp 还原）。

### T027b 三窗开箱

根目录运行 `settle-preview.cmd`。它会用 `settle_preview.txt` 加载种子 5 的短路线，关闭车流、骑手群及调参面板。第一单送达后停留到第 2350 步，回放自动按 Enter 合盖，2620 步退出。覆盖值仅本次有效。观察右下窗路面和车座、左窗掀盖握点以及合盖后的原始骑行比例。

## T029d 样板街画面与开销评测

Release 从根目录运行。先预热 C、A、B，再轮换顺序。计时与截图分开，串行执行，停止其它 GPU 工作。无需为试玩调整配置。

```powershell
New-Item -ItemType Directory -Force out/t029d | Out-Null
$base=@('--scene','delivery','--playtest','--replay','tests/replays/run_three_short.txt','--hidden','--steps','4100','--set','order.dist_min=50','--set','order.dist_max=60','--set','cars.enabled=0','--set','swarm.enabled=0')
foreach($tag in 'Cw','Aw','Bw','A1','B1','C1','C2','B2','A2','A3','B3','C3') {
    $extra=@()
    if ($tag.StartsWith('A')) { $extra=@('--set','street.enabled=0') }
    if ($tag.StartsWith('B')) { $extra=@('--set','street.facades=0') }
    & build/Release/delivery.exe @base @extra --fast --set street.profile=1 *> "out/t029d/$tag.log"
    if ($LASTEXITCODE) { throw $tag }
    Select-String -Path "out/t029d/$tag.log" -Pattern 'T029d Z[01] (frames|scene|parts|main|shadow)'
}
```

A 关街段，B 只开地面，C 为默认。Z0 步号 2590–2790，Z1 为 3510–4100，frames 是有效 / 提交，missed 是队列满，invalid 为配对异常，pairs 为有效区段数。默认阴影和路面事件开启，A/B 每帧 7 对，C 为 15 对。ms 是相邻渲染入口间隔，slow 为超过 1/60 秒的数量。cpu_us、gpu_us、draws、tris、leaf_B 依次是提交微秒、GPU 微秒、绘制次数、提交三角形、叶实例上传字节，均为中位数 / P95。scene 外层只计时间。其余分组与数据见 [T029d](../../docs/tasks/T029d-street-review.md)。

正常速度把 --fast 换为 --fps-cap 60，限帧等待不计入性能判断。截图按 T029 共用四步，玩家转角换为 out/playtest_20261215_154246.txt 和 4200、4202、4204 步。默认车流另去掉 cars 和 swarm 两项。CSV 回归保留 4100 步，完整组分别开关计时，核对文件哈希。
