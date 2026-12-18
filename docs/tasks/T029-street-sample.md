# T029 · 风格化半写实样板街道

- 状态：待验收，12/15 人确认 Q69 方案，见 D108
- 依赖：T010、T019、T020、T021（均完成）
- 需先审计划：是，随草稿一并确认
- 依据：design「画面风格」、D088 城市允许贴图、D090 保温袋参考图拟合、F026 风格意向。参考 out/city-style-ab-1215.png 右图。仅试验，不替换默认画风。

## 目标与范围

在现有 delivery 场景复用 run_three_short 种子 5 第二单内街，用相同骑行机位比较原版与样板。保留低多边形轮廓和明快配色，增加可信的材料、门窗尺度、店面纵深与树影。默认关闭，试验限定一段街道。

范围内为 src/game/scenes/city.cpp、city.h、shaders/street.vert、street.frag、同目录必要的街景材质辅助代码、config/tuning.json 新增 street.*、对应测试和文档。复用实例化网格、PBR、IBL、阴影。无外部资源、无新库。路网、碰撞、骑手、箱内、HUD、全城推广、F033 外圈、泛光均不动。

## 模型理解

1. 用原回放确定街段范围、朝向、地面类型和可用退界，固定同机位基线。用 street.enabled 切换，独立街景着色器避免污染共用实例材质。
2. 先看地面。按世界米制坐标生成多尺度沥青颗粒、色斑和铺装砖缝。让同一组特征控制底色、微法线与粗糙度，按像素覆盖范围过滤远处细纹。
3. 立面按建筑局部尺寸排布窗框、玻璃和首层橱窗。用少量实例做青绿与暖橙两类店面、遮阳棚和简化行道树，避开通行区域，检查投影。
4. 同光照对照原版、仅地面、完整样板。若沥青像砂纸或有重复块，再根据人提供的有尺度参照的近照分析粒径、频谱与对比度。照片不作贴图，单张照片不反推真实粗糙度。

风险：远处砖缝闪烁、立面拉伸、视觉装饰挡路。优先保证骑行可读性，无法安全安放的装饰减量。概念图只作方向，首版不承诺照片级效果。

## 验收与自测

- A1 原版、地面、完整样板同机位截图，近看铺装和店面，行进时检查重复与闪烁。人决定风格及是否追加参考图。
- A2 样板外与默认关闭保持原样，灯色、目标圈、手机和箱内不串材质。比较开关前后同回放的物理与订单 CSV，核对外圈第 2690 步和内街第 3660 步。
- A3 Debug / Release 编译，CTest，检查 GL 与着色器日志。相同机器、相同步段测 Release 开关耗时，截图另跑。新增纯逻辑覆盖单测。

回放用 --scene delivery --playtest --replay tests/replays/run_three_short.txt --fast --hidden --set order.dist_min=50 --set order.dist_max=60 --set cars.enabled=0 --set swarm.enabled=0。产物放 out/。完成后补算法说明与 L037。

## 检查记录

草稿阶段仅查阅 T023 材质实现及城市绘制路径，尚未实施或运行验收。

## 12/15 实施与验收

- 以 StreetSample 读取路网第 2 条横路的第一段，默认 62 m。种子 5 的 city / delivery 共用绘制，street.enabled 默认 0。启用后 street.facades=0 只看地面，=1 加店面与树。调节 street.grain、bay_m、tree_gap_m、teal 和 orange 可比较颗粒、开间、树距与配色。沿用现有 PBR、IBL、阴影和剔除，未改设计、物理、全局光照或第三方依赖。未下载素材。
- ✅ A1 实机。out/t029/ 内 original.png、paving.png、sample.png 为同一第 3660 步的原版、地面、完整样板，均已打开。首次观察发现斑马线压住停止线，改为按交通参数预留。entry.png（3510 步）、preview.png（3660 步）、side.png（3840 步）已检查店面、转角、树影和铺砖。preview-before.png 为预览对照。这组额外使用 --set order.beam_height=0 --set warn.hold_s=0 --set warn.gap_mm=1 --set warn.release_mm=0 --set warn.fade_out_s=0.01 便于看街景。红边是洒汤预警。🎮 移动中的闪烁、店面重复感、树冠侧看和是否需要实拍参考图待人判断。街景装饰无碰撞，无法阻止上人行道穿树。
- ✅ A2。before.csv、original.csv、sample.csv 三份 3660 步 CSV 的 SHA256 均为 2D48587CC602AE3C021440D3681D6E0F2ABB26124DCDE9F17A17BB8BF3BD41AC。末步位置 (−210.12875, −111.3633)，20.395 km/h。关闭样板的截图与修改前 PNG 哈希相同。第 2690 步 edge.png 左侧可见样板街转角，右侧 1100×900 像素与 out/visual-review-1215-2690.png 完全相同，外圈网格仍在。灯、目标圈、手机和餐品未串材质。
- ✅ A3。Debug / Release 编译无新增警告。两版全量 CTest 通过（334 用例，Debug 367.74 s，最后一次 Release 50.99 s），Debug 全量运行期间做了最后的显示调整，最终重编后再测 T029 通过 12 断言。Debug 种子 5 启动 60 步和 Release 上述回放均退出 0，未见意外 GL 或着色器错误。截图时有像素传输同步警告。配置仅新增 street 组。
- 性能粗测。相同 4100 步、2050 帧，Release --fast --hidden，无截图或 CSV。关开开关各 7245 / 6614 / 6399 / 6297 ms，含启动平均每帧约 3.1–3.5 ms。后台同时跑单测，整段多数时间在街外，不代表样板 GPU 单帧成本或全城表现。
- [算法说明](../algorithms/street-sample.md) 与 [L037](../learn/L037-T029-street.md)。后续优先看树冠的薄片感与店铺变化，暂不推广全城。

## 12/15 人工备注与精修建议（讨论中）

人反馈「比较普通且不够精细」，询问下一轮方案。对照 out/city-style-ab-1215.png 右图和 out/t029/side.png，主要差距在连续相同的橱窗、门头缺少前后层次、树冠分枝和接地细节。建议先取目标旁约 15–20 米，保留原版作对照。

1. 右侧暖橙面馆用一块中文门头、垂直侧招、内退门洞、取餐窗和暖灯建立识别点。隔壁切换为卷帘门或住宅入口，对面保留青绿店铺。局部挑檐、空调支架与墙脚收边交代尺度。
2. 近树用渐细分枝承托成簇的叶片，疏密随枝梢变化。对树池、门槛和墙脚做局部接触暗部。路面最后按需参考真实照片的颗粒尺度与明暗分布。
3. 同种子、原机位与原光照，用 3510、3660、3840 步及连续骑行对比，保留默认目标圈与预警，复核标志识别、玻璃视差、树冠侧看和闪烁，单测样板段帧耗时。无全城推广或新增碰撞授权。

## 精修共用基线

12/15 人认可分成四步起草。下表为待审方案，原 T029 保持待验收。各卡先按 D108 限在种子 5 的现有内街，正式推广、修改默认画风与 W6 排期另议。

| 草稿 | 本轮只回答一个问题 | D110 后的对照方法 |
|---|---|---|
| [T029a 面馆与相邻门面](T029a-noodle-shop.md) | 正常骑行能否认出目的地旁的面馆，侧看有没有进深？ | 默认随立面显示 |
| [T029b 分枝与叶簇](T029b-street-trees.md) | 从正面、侧面和投影能否读出同一棵树的结构？ | 与 a 的留图对照 |
| [T029c 路面与街边细节](T029c-street-materials.md) | 近处能否区分材质，移动时是否稳定？ | 与 b 的留图对照 |
| [T029d 整合与测量](T029d-street-review.md) | 哪些改动值得保留，代价各有多少？ | `street.profile` 只控制计时 |

### 共用回放与边界

- `street.enabled=0` 保持原游戏。D110 起默认启用街道与立面，首版留图见 out/t029/。`facades=0` 时不画店铺和树。复用默认相机、光照、目标光柱和预警。原有 `preview.png` 隐藏了光柱并调整过预警，正式对照用 `out/t029/sample.png` 或同参数现跑的样板图。
- 第 2 单目标坐标来自 `out/t029/sample.csv` 的 `order.dest_x/z`，约 (−192.17, −107.00) m。第 3510 步在路口朝东，剩 21.80 m。第 3660 步车速 20.40 km/h，剩 17.96 m。第 3840 步看右侧近景。定位时用这条回放选景，渲染时按静态街段选楼，不让门面随订单或相机移动。
- 每卡按下例分别跑上轮与本轮。PowerShell 从根目录执行，每组编译后用不同的 `$tag` 留存画面和数据，默认直接试玩。

```powershell
$exe = '.\build\Release\delivery.exe'
$base = @('--scene','delivery','--playtest','--replay','tests/replays/run_three_short.txt',
          '--set','order.dist_min=50','--set','order.dist_max=60',
          '--set','cars.enabled=0','--set','swarm.enabled=0')
$tag = 't029-base'
$extra = @()
$view = @('--set','street.enabled=1','--set','street.facades=1')
foreach ($step in 2690,3510,3660,3840) {
    & $exe @base @view @extra --hidden --fast --steps $step --screenshot "out/$tag-$step.png" *> "out/$tag-$step.log"
    if ($LASTEXITCODE -ne 0) { throw "$tag $step" }
}
& $exe @base @view @extra --hidden --fast --steps 4100 --log "out/$tag.csv" *> "out/$tag-run.log"
if ($LASTEXITCODE -ne 0) { throw "$tag CSV" }
```

- 各卡共用回归。另跑 `$view = @('--set','street.enabled=0')` 和 `$view = @('--set','street.enabled=1','--set','street.facades=0')`，验证回退。比较同回放 4100 步的 CSV 哈希与订单、车辆关键列。检查四帧实图，包括 2690 步外圈可见的街口及正常 HUD。连续观察用 `& $exe @base @view @extra --steps 4100`，不要把静帧当作无闪烁证明。计时不带截图、CSV 或帧率上限。
- 新增 .cpp 时重新配置。Debug、Release 构建检查新警告，跑 CTest 与 Debug 启动，查 GL / 着色器日志。新参数仅追加 `street.*`，说明单位、默认值和重建条件。GL 资源在渲染时创建，按需重建并释放。每卡同步算法说明、学习报告及工作流记录。
- 保留布局哈希、碰撞、物理、交通、导航与评分。建筑不可进入，装饰不侵入车道或引导玩家绕行。保留 `third_party` 原样，不新增库或下载。F033、玩家模型、全局后处理与全城生成不在本组卡内。
