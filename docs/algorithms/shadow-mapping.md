# 阴影映射（T021）

## 1. 解决什么问题

design.md「技术点」表：**实时阴影**（城市里的楼房和车辆，箱内的餐品）必做；W4 里程碑「有阴影」。
T019 之后画面偏「平」（D078），影子是明暗对比最主要的来源。tech-spec §6 已定方案：城市用一张方向光阴影图（4096²，正交投影跟随玩家，带 PCF）；箱内用一盏灯配独立的阴影图。

## 2. 原理与公式

### 2.1 「在不在影子里」= 「光源看不看得见我」

点 P 在影子里，当且仅当从 P 朝光源方向 L 看过去，路上有别的表面。直接在着色器里对每个像素做光线求交太贵（城市几百栋楼）。
**阴影映射**（Williams 1978）把这个问题换成两次光栅化：

1. **阴影 pass**：把相机放到光源处，只画深度。深度缓冲（就是课上的 Z-buffer）里每个像素存的是「这个方向上离光源最近的表面有多远」，记为 `d_min(u, v)`。这张深度图就是**阴影图**。
2. **主 pass**：正常从玩家相机画。每个像素把自己的世界坐标 P 用同一个光源矩阵变换，得到 `(u, v, d_P)`：
   - `d_P ≤ d_min(u, v)`：自己就是光源看到的最近表面 → 受光；
   - `d_P > d_min(u, v)`：光到达自己之前已经被更近的东西截住 → 在影子里。

### 2.2 方向光用正交投影

太阳很远，光线互相平行，所以「站在光源处的相机」用**正交投影**（课上的 `glOrtho`）：没有近大远小，深度和距离成正比。
光的观察矩阵 = `lookAt(0, −L, up)`（只取旋转），投影 = `ortho(cx−R, cx+R, cy−R, cy+R, near, far)`，`(cx, cy)` 是阴影图中心在光空间里的坐标，R 是覆盖的半宽。

- 正方形 ±R 投到地面上是一个平行四边形：光空间的 x 轴是水平的，地面上覆盖 ±R；y 轴是斜的，地面上覆盖 ±R / sin(高度角)。所以**保证**覆盖的是地面上半径 R 的圆盘。
- 深度范围：地面上离中心 R 的点，沿光线方向前后相差 `R / tan(高度角)`；往光源那边再多留 `depth_extra`（最高的楼顶，否则远处高楼的影子会缺一截）。

### 2.3 自阴影条纹（shadow acne）和偏移

阴影图一个纹素覆盖地面上 `texel = 2R / N` 宽的一块（R = 90 m、N = 4096 时约 4.4 cm；人手调后 R = 68.8 m、N = 5980，约 2.3 cm）。表面和光线成角度 θ 时，这一块各处离光源的真实距离差约 `texel · tanθ`，图里却只存一个值 → 一半的点「比记录的远」，误判为被自己挡住，受光面出现一道道条纹。两种偏移（`shadow.glsl:30`）：

- **法线偏移**：采样点沿法线外推 `texel · normal_offset · (0.3 + sinθ)`，越斜推得越多，推出那一小块；
- **深度偏移**：比较时再让 `bias` 米（换算成 [0,1] 深度值 = bias / 深度范围），吃掉浮点误差。

偏移太大时影子会和物体脱开（**peter panning**，物体像悬空），所以都只给刚刚够的量。另外**地面块不画进阴影图**：它们只接收影子，面积最大的一片自阴影就不存在了（代价是 15 cm 的路缘没有影子）。

### 2.4 PCF：软一点的边

直接比较一次，影子边缘是一格一格的锯齿。**PCF**（percentage-closer filtering，Reeves 1987）：在周围取几个点**分别比较、再平均**，得到 0..1 之间的「受光比例」。
注意顺序是「先比较再平均」：对深度取平均再比较是错的——楼顶和地面的深度平均出来是半空中，什么也说明不了。

实现上两层叠加（`shadow.glsl:39`）：
- 硬件 PCF：深度纹理开 `GL_COMPARE_REF_TO_TEXTURE` + `GL_LINEAR`，一次 `texture()` 硬件比较相邻 2×2 个纹素并按双线性权重混合；
- 3×3 次这样的采样，间距 `pcf` 个纹素，合起来是约 4×4 纹素的软边。

### 2.5 防闪：按纹素对齐

阴影图跟着玩家走。如果中心连续移动，阴影图的纹素网格相对世界每帧挪一个零头，同一个楼角每帧落在纹素里的不同位置，锯齿边缘就会「爬」、闪。
解决办法（`shadow.cpp:25`）：把中心变到光空间后，x、y **取整到纹素的整数倍**，网格整格整格地挪 —— 世界里的一个点永远落在纹素里的同一个位置。单元测试 `test_shadow.cpp`「纹素对齐」检查这一点。

### 2.6 只挡直射光

PBR 着色（T019）里，太阳是直射项，天空是环境项。影子里看不到太阳，但仍看得见天空，所以 `sunVis` 只乘直射项（`pbr.glsl:90`）：

`Lo = (kd·albedo/π + D·G·F / (4·N·L·N·V)) · E_sun · N·L · sunVis + 环境光`

### 2.7 边缘渐隐

阴影图只覆盖玩家周围一块。阴影图最外面 10% 的范围里，`sunVis` 用 smoothstep 渐渐过渡到 1（无阴影），不会在地上留一条硬线（`shadow.glsl:47`）。

### 2.8 箱内：主光 + 补光（D080）

摄影和舞台布光的老办法：**主光**（key light）决定明暗和影子的方向；**补光**（fill light）从另一侧打一盏弱一些的灯，**不投影子**，只把主光照不到的背光面和影子里提亮一点，暗部才看得清细节。影子只有一层（主光的）。

箱内主光在左后上方 (−0.3, 1, 0.5)、辐照度 2.8，投影子；补光在右后上方 (0.3, 1, 0.5)、0.8（主补比约 3.5 : 1）。着色时：

`Lo = 主光直射 · sunVis + 补光直射 + 环境光`

补光项和主光是同一个 Cook-Torrance 公式（`pbr.glsl` 的 `directPbr`），只是不乘可见度。补光不画阴影图，所以几乎不花额外的时间。

先做过「两盏灯各一张阴影图」的版本：每个物体投下两道交叉的影子，像舞台上的双影，人否掉了。真实的柔和光源（比如一块大的灯箱）也只是让影子边缘变软，不会出现两道分开的影子。

## 3. 实现

- **一套绘制代码画两遍**：阴影 pass 调用的就是主 pass 的 `drawWorld()` 和 `drawPlayer()`，只是 `ViewFrame` 里的 `viewProj` 换成光的矩阵、`shadowPass = true`。各着色器 `main()` 第一行 `if (uShadowPass > 0.5) return;`：深度照常写，跳过整个 PBR。
- **剔除按当前 pass 的视锥**：`cullViewProj` 在主 pass 是骑行相机，在阴影 pass 是光的正交视锥。相机背后、看不见的高楼也会被画进阴影图，影子才不会在转头时突然出现。
- **LOD 按骑行相机的距离选档**，两遍距离相同，所以档位一致；换档只可能发生在先画的阴影 pass 里，统计时两遍相加。
- **阴影 pass 不画**：地面块、调试叠加层、送单的光圈和光柱（发光的路标）、天空。
- **纹理单元 5**：着色器里 `layout(binding = 5) uniform sampler2DShadow`。画阴影图时这张纹理不能同时绑在采样单元上（读写同一张纹理），也不能空着（NVIDIA 报「未定义行为」），所以那时绑一张 1×1 的占位深度纹理（`bindShadowTexture`）。
- **箱内**：主光一张独立的 2048² 阴影图（补光不投影子，见 2.8），正交投影罩住整个箱子（半宽 = 外壳对角线的一半 + 2 cm），一个纹素约 0.4 mm。投影物：左、右、前三面箱壁、碗、纸盒、薯条；汤是半透明的，不投影；靠相机的后壁是剖开给人看的那面，默认不投（`boxview.shadow_back_wall`）。接收：箱壁、箱底（`box_floor.frag`）、碗、薯条、汤面（`soup.frag`，只挡灯直射的漫反射和高光）。

## 4. 代码位置

| 内容 | 位置 |
|---|---|
| light-space 矩阵、纹素对齐 | `src/gfx/shadow.cpp:14` `directionalShadow` |
| 阴影图（深度纹理 + FBO、比较模式、边框） | `src/gfx/shadow.cpp:51` `ShadowMap::begin` |
| 占位深度纹理 | `src/gfx/shadow.cpp:90` `bindShadowTexture` |
| 着色器采样：偏移、PCF、渐隐 | `shaders/common/shadow.glsl:20` `sunShadow` |
| 只挡直射项 | `shaders/common/pbr.glsl:90`（一盏直射光的公式 `directPbr` 在 `:68`） |
| 箱内补光（不投影子） | `shaders/common/pbr.glsl:110` `fillPbr`；汤面在 `soup.frag` 里另算；C++ 在 `src/box/box_scene.cpp:454` `setBoxLights` |
| 城市的阴影 pass | `src/game/scenes/ride_flat.cpp:337` `renderShadowMap`；主 pass 绑定在 `applyFrameUniforms`（`:450`） |
| 阴影 pass 里跳过统计、调试层 | `src/game/scenes/city.cpp:533`；`delivery.cpp:233` |
| 箱内的阴影 pass | `src/box/box_scene.cpp:522` `renderShadowMap`、`:472` `drawSolids` |
| 单元测试 | `tests/unit/test_shadow.cpp` |

## 5. 参数

| tuning | 默认 | 作用 |
|---|---|---|
| `shadow.enabled` | 1 | 0 = 关掉，画面和 T019 逐像素相同 |
| `shadow.size` | 5980（人调，D079） | 阴影图边长。越大边缘越细，显存 = 边长² × 4 字节（143 MB） |
| `shadow.radius` | 68.8 m（人调） | 覆盖半宽。越大影子画得越远，但纹素越粗（68.8 m / 5980 → 2.3 cm） |
| `shadow.ahead` | 0.502（人调） | 中心放在玩家前方 ahead × radius：身后约 34 m、前方约 103 m |
| `shadow.depth_extra` | 252.9 m（人调） | 往太阳方向额外留的深度，要大于最高的楼 |
| `shadow.normal_offset` | 1.5 纹素 | 太小出条纹，太大影子脱开 |
| `shadow.bias_cm` | 2 cm | 深度偏移 |
| `shadow.pcf` | 0.949 纹素（人调） | PCF 采样间距，越大边越软 |
| `boxview.shadow_*` | 2048、1.5、0.3 mm、1.5 | 箱内的对应参数 |
| `boxview.shadow_back_wall` | 0 | 靠相机的后壁投不投影子 |
| `boxview.light_x / light_z / light_sun` | −0.3 / 0.5 / 2.8 | 箱内主光（投影子）：方向 normalize(x, 1, z)。T019 写死成 (0.3, 1, 0.5)，T021 挪进 tuning 并换到左边 |
| `boxview.fill_x / fill_z / fill_sun` | 0.3 / 0.5 / 0.8 | 箱内补光（不投影子，D080）；`fill_sun` = 0 就是 T019 那样只有一盏灯 |
| `light.azimuth / elevation` | 219.9° / 60.6°（人调） | 太阳方向（T003 起就有）：高度角越小影子越长 |

## 6. 局限与可能的改进

- **只有一级**：近处和远处一个纹素一样宽（不像透视投影近处密），所以「近处清楚」和「远处有影子」只能二选一。人调参时发现的正是这一点：把 `radius` 拉小，影子最清楚，但远处的影子没了；这比加大阴影图边长更管用，因为纹素宽 = 2·radius / 边长，radius 减半等于边长翻倍，却不多花显存。现在的取舍是前方约 103 m 以内有影子。改进：**级联阴影（CSM）**，按距离分 3–4 段，近处一张小 radius 的图、远处一张大 radius 的图，两头都要。
- **软硬一样**：真实的影子离投影物越远越软（太阳有 0.5° 的张角），PCF 的软边宽度是固定的。改进：PCSS（先搜索遮挡物的平均深度，再按距离定 PCF 半径）。
- **路缘没有影子**：地面块不画进阴影图。
- **汤不投影**：半透明物体要用深度 + 透射率的阴影图，这里不做。
- **环境光不受遮挡**：楼与楼之间的窄巷子里环境光应该更暗（AO），这里没有。

## 7. 参考文献

- L. Williams. *Casting Curved Shadows on Curved Surfaces*. SIGGRAPH 1978.（阴影映射）
- W. Reeves, D. Salesin, R. Cook. *Rendering Antialiased Shadows with Depth Maps*. SIGGRAPH 1987.（PCF）
- D. Holbert. *Normal Offset Shadows*. GDC 2011.（法线偏移）
- Microsoft. *Common Techniques to Improve Shadow Depth Maps*（纹素对齐、stabilized shadow maps）.
- LearnOpenGL. *Shadow Mapping*. https://learnopengl.com/Advanced-Lighting/Shadows/Shadow-Mapping
