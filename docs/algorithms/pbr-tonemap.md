# PBR + HDR + 色调映射（T019）

## 1. 解决什么问题

design.md「技术点」表里的两项必做：**基于物理的材质**（餐具、包装、餐品、铝箔内衬）和**后处理：色调映射**（「PBR 的高亮度压回屏幕范围」，D040）。T019 先把整条渲染链路换成物理正确的形式，后面的 IBL（T020）、阴影、材质卡、泛光（W5）都是往这条链路上加东西：

```
着色器（线性 HDR）──► RGBA16F 画布 ──► 曝光 × 色调曲线 ──► sRGB 编码 ──► 窗口 ──► ImGui 界面
```

画面风格不变（D012）：城市还是不贴图的低多边形色块，只是每次 draw call 带一个粗糙度和金属度。

## 2. 原理与公式

### 2.1 线性空间和 sRGB（伽马）

显示器的亮度和信号不是正比关系，大约是 `亮度 ∝ 信号^2.2`。所以图片、调色板、tuning 里存的颜色都是**编码过的**（sRGB）：信号 0.5 的灰只有约 21% 的亮度。

光是能量，能量能直接相加、相乘：两盏灯照同一点，亮度相加；反照率 0.5 的表面反射一半的光。这些运算只有在**线性空间**（数值 ∝ 能量）里才对。所以：

1. 输入的颜色先**解码**：`linear = ((c + 0.055) / 1.055)^2.4`（c ≤ 0.04045 时 `c / 12.92`）。
2. 所有光照在线性空间里算。
3. 最后一步才**编码**回去：`c = 1.055·linear^(1/2.4) − 0.055`（linear ≤ 0.0031308 时 `12.92·linear`）。

T019 以前没有这两步：光照的加法、乘法其实是在编码过的数值上做的。D077 定：现有的颜色一律当 sRGB 解释，这样以前调好的颜色意思不变。

### 2.2 Cook-Torrance 微表面模型

课上的 Phong 模型是「环境光 + 漫反射 + 高光」三项。PBR 还是这三项，只是每一项都换成有物理依据的公式，而且**能量守恒**：反射出去的光不会比照进来的多。

微表面理论：宏观上平的表面，微观上是无数朝向各异的小镜面。只有法线恰好等于半程向量 `H = normalize(L + V)` 的小镜面，才会把光从光源方向 L 反射到视线方向 V。

出射辐亮度（太阳这一项）：

```
Lo = ( kd · albedo / π  +  D·G·F / (4 · (N·L) · (N·V)) ) · E · (N·L)
```

| 符号 | 含义 |
|---|---|
| E | 太阳垂直照射时的辐照度（颜色 × 强度），`uSunColor` |
| albedo | 反照率（物体颜色，线性） |
| α = roughness² | GGX 的粗糙度参数（Disney 的重新映射：拖动粗糙度时变化更均匀） |
| D | 法线分布 GGX：`α² / (π · ((N·H)²(α² − 1) + 1)²)`。朝向 H 的小镜面占多少：α 小时是又高又窄的尖峰（小而亮的高光），α 大时又矮又宽 |
| G | 几何遮蔽 Smith × Schlick-GGX：`G1(x) = N·x / (N·x·(1 − k) + k)`，`k = (roughness + 1)² / 8`，`G = G1(V)·G1(L)`。斜着看、斜着照时小镜面互相挡住 |
| F | 菲涅耳 Schlick：`F0 + (1 − F0)(1 − H·V)^5`。正对着看反射 F0，掠射时趋近 100% |
| F0 | 非金属约 0.04；金属等于它的颜色：`F0 = mix(0.04, albedo, metallic)` |
| kd | `(1 − F)(1 − metallic)`：被镜面反射掉的光不再进入材质；金属没有漫反射 |

漫反射项里的 1/π：Lambert 表面向整个半球均匀散射，对半球积分 `∫cosθ dω = π`，除以 π 才能量守恒。所以要让漫反射和改前一样亮，太阳的 E 要约 π 倍（`light.sun_intensity` 默认 3.14）。

### 2.3 环境光（T020 换成 IBL 之前的过渡；T020 起只在 `ibl.enabled = 0` 时用，IBL 见 [ibl-skybox.md](ibl-skybox.md)）

没有环境贴图时，用「半球光」近似天空：天空半球亮度 `uAmbientSky`，地面半球亮度 `uAmbientGround`，朝向 n 看到的环境亮度 `hemisphere(n) = mix(地面, 天空, n.y/2 + 1/2)`。

- 漫反射：`kdEnv · albedo · hemisphere(N)`（albedo/π 乘上对半球积分得到的 π·L）。
- 镜面：`(F0·A + B) · hemisphere(Rb)`。R 是反射方向；粗糙时反射方向很散，所以用 `Rb = normalize(mix(R, N, α))` 向法线靠拢。(A, B) 是 split-sum 近似里 BRDF 对半球的积分，本来要预计算一张查找表（BRDF LUT），这里用 Karis 2014 的解析拟合 `envBrdfApprox`。

T020 会把 `hemisphere(N)` 换成辐照度图、`hemisphere(Rb)` 换成预滤波环境图、`envBrdfApprox` 换成真正的 LUT，接口不变。

### 2.4 HDR 和色调映射

太阳直射的白墙、刹车灯，线性亮度可以远大于 1。8 位的窗口只能存 0..1，以前超过 1 就被截断成纯白，亮处没有层次。所以：

1. 场景画进 **RGBA16F** 的画布（半精度浮点，最大约 65504），亮度原样保存。
2. **曝光**：整体乘 `post.exposure`，相当于相机的光圈 / 快门。
3. **色调曲线**：把 [0, ∞) 压到 [0, 1]。
   - Reinhard：`x / (1 + x)`。暗处 ≈ x，亮处逼近 1，永远到不了。整体偏灰。
   - ACES（Stephen Hill 的 RRT + ODT 拟合）：先乘矩阵转到 ACES 的色彩空间，每通道套一条有理函数 `(v(v + 0.0245786) − 0.000090537) / (v(0.983729v + 0.4329510) + 0.238081)`（S 形：暗部压一点，中间提对比，亮部柔和地卷到 1），再转回来。亮的颜色会向白色「褪」，像胶片过曝。
4. **sRGB 编码**，输出到窗口。ImGui 之后再画，界面颜色不受曝光影响。

## 3. 实现

- 一个格子一张 HDR 画布：骑行格、保温箱各一张（`gfx::PostProcess`），和格子一样大，色调映射时 1:1 贴回去。
- 颜色解码的位置：uniform 光照（太阳、环境光、雾色）在 CPU 上解码（`gfx/color.h`，每帧一次）；物体颜色在着色器里解码（实例颜色在顶点着色器，uniform 颜色在片元着色器）。
- 材质按 draw call 给（uniform `uRoughness`、`uMetallic`），不改实例数据布局：默认 `mat.rough`；车漆、车窗、玩家车架、头盔、箱子外壳单独设。
- 自发光（亮着的红绿灯格、刹车灯）：`颜色 × post.emissive`，不算光照、不加雾。`post.emissive` > 1 时 ACES 会把亮红推向橙色（2.0 时红灯像黄灯），所以默认 1。
- 雾在线性空间里混合，雾色 = 解码后的地平线色 × `sky.intensity`，和天空接得上。
- 汤（`soup.frag`）：只解码颜色、太阳改用 E/π，着色模型不动（「液体着色」卡再改）。
- 箱底湿痕（`box_floor.frag`）：T008 的「变暗 + 额外加一块 Blinn-Phong 高光」改成直接改 PBR 的两个参数：反照率变暗、粗糙度从 `boxview.rough` 降到 `stain.wet_rough`。
- 着色器 `#include`（`gfx::expandIncludes`）：只展开一层，前后插 `#line 1 k` 和 `#line n+1 0`，驱动报错的「源串号(行号)」由 `formatShaderLog` 对回原文件；被包含的文件也参与热重载。

## 4. 代码位置

| 内容 | 位置 |
|---|---|
| GGX、Smith、Schlick、环境光、shadePbr、雾 | `shaders/common/pbr.glsl:28`、`:37`、`:45`、`:50`、`:54`、`:63`、`:94` |
| sRGB 编解码、Reinhard、ACES（GLSL） | `shaders/common/color.glsl:6`、`:13`、`:21`、`:25` |
| 同一套公式的 CPU 版（单元测试 `tests/unit/test_color.cpp`） | `src/gfx/color.h:18`–`:56` |
| 色调映射 pass | `shaders/post/tonemap.frag`、`src/gfx/postprocess.cpp:21`（begin）、`:35`（resolveTo） |
| 骑行格接入、帧 uniform 解码 | `src/game/scenes/ride_flat.cpp:262`、`:370` |
| 保温箱接入、箱内灯光 | `src/box/box_scene.cpp`：`setBoxLights`、`renderTo` 末尾 `m_post.resolveTo` |
| `#include` 展开 | `src/gfx/shader.cpp:81` |

## 5. 参数

| tuning | 默认 | 作用 |
|---|---|---|
| `post.exposure` | 1.4 | 曝光。1.4 时 `delivery` 同一帧的亮度和改前接近 |
| `post.tonemap` | 2 | 0 不映射、1 Reinhard、2 ACES |
| `post.emissive` | 1.0 | 自发光倍数 |
| `light.sun_intensity` | 3.14 | 太阳辐照度倍数（≈ π） |
| `light.ambient_intensity` | 2.0 | 环境光倍数：在线性空间里相加后环境光占比变小，2.0 时阴影面的亮度和偏蓝程度和改前接近 |
| `sky.intensity` | 1.0 | 天空亮度倍数，雾色跟着变 |
| `mat.rough` / `mat.car_paint_rough` / `mat.car_glass_rough` / `mat.frame_rough` / `mat.frame_metal` / `mat.helmet_rough` | 0.85 / 0.3 / 0.08 / 0.35 / 0.8 / 0.3 | 材质 |
| `boxview.light_sun` / `light_sky` / `light_ground` | 2.8 / 0.22 / 0.056 | 箱内灯光（线性），按截图对到改前 |
| `boxview.rough` / `boxview.bowl_rough` / `stain.wet_rough` | 0.6 / 0.25 / 0.12 | 箱内材质；湿痕处粗糙度插值到 `stain.wet_rough` |

## 6. 局限与可能的改进

- **画面比改前「平」**：光照在线性空间相加，亮面和暗面的差别经过 sRGB 编码后变小；每个表面还多了约 4% 的天空反射（黑轮胎看起来是深灰）。这是物理上对的，但低多边形风格可能想要更强的明暗对比——可以降 `light.ambient_intensity`、提 `post.exposure`，由人拍板。
- **ACES 会让饱和色变淡**（车漆的黄、楼房的奶油色）。想保色可以换成只压亮度不压色度的映射（按亮度做 Reinhard 再按比例缩放 RGB）。
- **汤变淡**：汤是半透明的，在线性空间里混合时碗底透上来的比例比以前大；汤的着色模型留给「液体着色」卡（按通道的 Beer–Lambert 吸收会更饱和）。
- ~~**环境光只是半球近似**：光滑表面看不到真正的倒影，要等 T020 的 IBL。~~ T020 已做，见 [ibl-skybox.md](ibl-skybox.md)。
- 曝光是手动的；自动曝光（按画面平均亮度慢慢调）是加分项。
- 没有 MSAA；HDR 画布上做 MSAA 要先 resolve 再色调映射。

## 7. 参考文献

- B. Karis, *Real Shading in Unreal Engine 4*, SIGGRAPH 2013 Course（GGX、Schlick-GGX 的 k、split-sum）。
- B. Karis, *Physically Based Shading on Mobile*, 2014（`envBrdfApprox` 的解析拟合）。
- B. Walter et al., *Microfacet Models for Refraction through Rough Surfaces*, EGSR 2007（GGX）。
- S. Hill, ACES 拟合（BakingLab，MIT 许可）。
- J. de Vries, *LearnOpenGL: PBR*（Cook-Torrance 的实现顺序）。
- IEC 61966-2-1（sRGB 传递函数）。
