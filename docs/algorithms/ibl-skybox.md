# IBL + 天空盒（T020）

## 1. 解决什么问题

design.md「技术点」表里的必做项**天空盒与环境反射**：城市要有天空，液面和铝箔上要有反射。T019 的环境光只是「半球光」：朝上的面加一种天空色，朝下的面加一种地面色。这样光滑表面上看不到任何倒影，车漆、金属只能靠太阳那一个高光点显得「亮」。

T020 做两件事：

1. **天空盒**：程序化天空（按仰角渐变 + 太阳圆盘和光晕）烘成一张 cubemap，按视线方向画在背景上。以前的天空是贴在屏幕上的渐变，和视线方向无关。
2. **IBL（基于图像的光照）**：把环境光从「两种颜色」换成「对整张天空图的积分」，分漫反射和镜面两部分，预先算好三张图，着色时查表。保温箱里用同一套管线，只是环境图换成「箱内环境图」（D081）。

## 2. 原理与公式

### 2.1 渲染方程里的环境光

一个点朝视线方向 V 发出的亮度：

$$L_o(V) = \int_{\Omega} f(L, V)\, L_i(L)\, (N\cdot L)\, dL$$

课上的 Phong 模型把入射光拆成几盏「点光源」再加一个常数 $k_a$。IBL 的想法是：**环境本身就是一个光源**，它从每个方向 $L$ 照过来的亮度 $L_i(L)$ 就记在天空盒的 cubemap 里。积分要对整个半球做，每帧每像素现算太慢，所以拆成能预计算的几部分。

PBR 的 BRDF $f$ = 漫反射 $k_d\,\text{albedo}/\pi$ + 镜面（Cook-Torrance），积分也拆成两项。

### 2.2 漫反射：辐照度图

漫反射部分 BRDF 是常数，提到积分外面：

$$L_{\text{diffuse}} = k_d\,\frac{\text{albedo}}{\pi}\int_{\Omega} L_i(L)\,(N\cdot L)\,dL = k_d\,\text{albedo}\cdot \underbrace{\frac{E(N)}{\pi}}_{\text{辐照度图}}$$

$E(N)$ 只和法线方向有关：对每个 $N$ 预先算一次，存进一张小 cubemap（32²，它本身就是天空的「极度模糊版」）。积分用球坐标均匀步进，$dL = \sin\theta\,d\theta\,d\phi$：

$$\frac{E(N)}{\pi} \approx \frac{1}{\pi}\sum L_i\cos\theta\sin\theta\,\Delta\theta\Delta\phi = \pi\cdot\frac{\sum L_i\cos\theta\sin\theta}{N_\theta N_\phi}$$

（$\Delta\theta\Delta\phi = \frac{\pi/2}{N_\theta}\cdot\frac{2\pi}{N_\phi}$，所以前面是 $\pi^2/(\pi\, N_\theta N_\phi)$。）存 $E/\pi$ 的好处：单位和 T019 半球光的 `hemisphere(n)` 一样，着色器里只是把那一个函数换成查表。

### 2.3 镜面：split-sum（Karis 2013）

镜面部分的 BRDF 依赖 $L$、$V$、粗糙度，没法像漫反射那样只存一个方向。Karis 的近似把积分拆成两个积分的乘积：

$$\int L_i\, f_{\text{spec}}\,(N\cdot L)\,dL \approx \underbrace{\frac{\sum_k L_i(L_k)(N\cdot L_k)}{\sum_k (N\cdot L_k)}}_{\text{① 预滤波环境图}} \cdot \underbrace{\int f_{\text{spec}}\,(N\cdot L)\,dL}_{\text{② BRDF LUT}}$$

- **① 预滤波环境图**：环境按 GGX 波瓣「模糊」后的样子。为了能预计算，假设 $N = V = R$（正对着看），于是每个反射方向 $R$ 只算一次。粗糙度越大越模糊、分辨率可以越低 → 每级 mip 存一个粗糙度（mip 0 = 0，mip 4 = 1），着色时 `textureLod(R, 粗糙度 × 4)`。
- **② BRDF LUT**：把 Schlick 菲涅耳 $F = F_0 + (1-F_0)(1-v\cdot h)^5$ 代进去，$F_0$ 能提到积分外：

  $$\int f_{\text{spec}}(N\cdot L)\,dL = F_0\cdot A + B$$

  $A$、$B$ 只和 $(N\cdot V,\ \text{粗糙度})$ 有关，**和环境、材质颜色都无关**，整个程序算一张 256² 的表就够了。

最终：$L_{\text{spec}} = \text{prefiltered}(R, r)\cdot(F_0 A + B)$。

### 2.4 重要性采样和 Hammersley 序列

① 和 ② 都是蒙特卡洛积分。均匀撒样本的话，光滑表面的 GGX 波瓣很窄，绝大多数样本落在波瓣外面、白算。**重要性采样**按 GGX 的分布 $D(h)(n\cdot h)$ 去抽半程向量 $h$：

$$\cos\theta_h = \sqrt{\frac{1-\xi_2}{1+(\alpha^2-1)\xi_2}},\quad \phi = 2\pi\xi_1,\quad \alpha = r^2$$

样本自然集中在波瓣里。随机数 $(\xi_1, \xi_2)$ 用 **Hammersley 序列**（第 $i$ 个点 = $(i/N,\ i\text{ 的二进制位倒过来当小数})$），比纯随机均匀得多，同样的样本数误差小得多（单元测试：样本数 ×4，结果变化 < 2%）。

② 里每个样本的权重化简后是 $G\cdot(v\cdot h)/((n\cdot h)(n\cdot v))$（pdf 和 $D$ 约掉了）。几何项 $G$ 用 Smith + Schlick-GGX，IBL 时 $k = \alpha/2$（直射光用的是 $(r+1)^2/8$：Karis 说那是给点光源「去过亮」的修正，不适合环境光）。

**预滤波时的 mip 选择**（Colbert & Křivánek 2007）：每个样本「代表」的立体角 $\Omega_s = 1/(N\cdot pdf)$，比源图一个纹素的立体角 $\Omega_p = 4\pi/(6 w^2)$ 大多少，就从源图模糊多少级的 mip 取：$\text{lod} = \tfrac12\log_2(\Omega_s/\Omega_p) + 1$。不这样做的话，太阳光晕这种亮的小区域会在粗糙的 mip 上变成一颗颗噪点。

### 2.5 天空：按仰角渐变（D082）

天空盒的每个方向 $d$：

- 仰角映射 $t = \text{smoothstep}\big((\text{仰角}/90°)^{p}\big)$，$p$ = `sky.blend_pow`（默认 0.15：离地平线约 10° 就大部分是天顶色，骑行画面里那一小条天空也能看到深蓝）；颜色 = `mix(sky.horizon, sky.zenith, t)`，在 sRGB 里插值（和以前的屏幕渐变一样），插值完解码成线性。
- 太阳：圆盘（`sky.sun_size` 角半径，亮度 `sky.sun_disk` × 太阳颜色）+ 光晕 $(d\cdot L)^{\text{glow\_pow}}$ × `sky.glow`。
- 地平线以下 = 被太阳照着的地面：$\text{albedo}_{\text{地面}}/\pi \cdot E_{\text{sun}}\sin(\text{高度角})$ × `ibl.ground_bounce`。

**太阳不进 IBL**：同一个着色器烘两张图，给眼睛看的那张带太阳圆盘，给 IBL 的那张不带（只留光晕）。太阳已经是直射光，还有影子；环境图里再放一个太阳，就把太阳算了两遍，影子里的东西也会被「环境里的太阳」照亮。

### 2.6 「天空深蓝，城市不太蓝」（D082）

物理上，阴影里的东西只被天空照亮，天空是蓝的，影子就是蓝的。人要的是天空深蓝、城市不要那么蓝，两个办法：

1. IBL 源图的下半球是被太阳照着的灰色地面（2.5），朝侧面、朝下的面收到一部分不偏蓝的反光；
2. 环境光（漫反射和镜面）再做一次保亮度的去饱和：$c' = \text{mix}(\text{luma}(c),\ c,\ s)$，$s$ = `ibl.saturation`（默认 0.5）。**只作用于照明**，天空盒本身不变。这是为画面做的让步，不是物理。

### 2.7 箱内环境图（D081）

保温箱是开口朝上的盒子。从碗心往外看：穿过箱口的方向亮（外面的灯和天空），其余方向撞上箱壁、箱底，暗。这和汤面倒影（`soup.frag` 的 `boxRadiance`）是同一个模型，这次烘进 cubemap，再走同一套 IBL 预计算。

亮度沿用 T019 的两个参数的意思：

- 朝下的面只看得到箱壁、箱底 → 箱壁亮度 $L_w$ = `boxview.light_ground`；
- 朝上的面看到的余弦加权半球里，有比例 $f$ 穿过箱口（`gfx::openingFraction`，蒙特卡洛算，默认尺寸约 29.6%）：$f L_o + (1-f) L_w$ = `boxview.light_sky`，反推出箱口亮度 $L_o$（默认 0.61）。

所以箱底、碗口这些朝上的面亮度不变（实测辐照度图 +Y = 0.214，目标 0.22），竖直的箱壁变暗（以前半球光给它 0.14，现在它主要看到对面的暗箱壁）——这是真实的。

## 3. 实现

- **烘焙流程**（每次参数变了才做；本机 Release 实测城市约 8 ms、箱子约 5 ms）：
  1. `Sky::update`：`sky_bake.frag` 画进 cubemap 的 6 个面（每个面一个全屏三角形，片元自己算方向），生成 mip。
  2. `Ibl::build`：辐照度图（从源图 mip 3 取，步长 0.05 rad）、预滤波图（128²，5 级，512 样本）、BRDF LUT（256²，1024 样本，只算一次，读回 20 个点和 CPU 版对照，最大误差 0.0005）。
- **画到 cubemap 的一个面**：把那个面挂到 FBO 的颜色附件上（`glNamedFramebufferTextureLayer`），当普通 2D 画布画。面的方向表见 `common/ibl.glsl` 的 `cubeDir`，和 GL 规范一致（单元测试：方向 → 面 → 方向能换回来）。
- **画天空盒**：全屏三角形，用 $(\text{proj}\cdot\text{view})^{-1}$ 把像素还原成远平面上的点，减相机位置得视线方向。关深度测试最先画，物体都盖在它上面。
- **纹理单元**：辐照度图 6、预滤波图 7、BRDF LUT 8（阴影图是 5）。IBL 没准备好时绑 1×1 的占位纹理，`uIblOn = 0`，着色器走 T019 的半球光。
- **热改**：tuning 改了天空参数、太阳方向，或者烘焙着色器热重载（程序号变了），下一帧重烘。
- 模拟不受影响：只改画面，45 条回放的 CSV 逐字节不变。

## 4. 代码位置

| 内容 | 位置 |
|---|---|
| cubemap 方向、Hammersley、GGX 重要性采样（GLSL） | `shaders/common/ibl.glsl:14`、`:26`、`:39` |
| 程序化天空、箱内环境 | `shaders/ibl/sky_bake.frag`、`shaders/ibl/box_env.frag` |
| 辐照度图、预滤波图、BRDF LUT | `shaders/ibl/irradiance.frag`、`prefilter.frag`、`brdf_lut.frag` |
| 天空盒 | `shaders/skybox.frag`、`src/gfx/sky.cpp:64` |
| 着色时的环境光（IBL / 半球光、去饱和） | `shaders/common/pbr.glsl:94`、`:103` |
| CPU 版公式（单元测试用）、箱口比例 | `src/gfx/ibl.cpp:80`、`:109` |
| 烘焙流程 | `src/gfx/ibl.cpp:173`（画进 cubemap）、`:202`（`Ibl::build`）、`src/gfx/sky.cpp:24` |
| 城市接入 | `src/game/scenes/ride_flat.cpp:259`（`updateSkyAndIbl`）、`:296`（`drawSky`） |
| 箱子接入 | `src/box/box_scene.cpp:482`（`updateEnv`） |
| 单元测试 | `tests/unit/test_ibl.cpp` |

## 5. 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `ibl.enabled` | 1 | 0 = T019 的屏幕渐变天空 + 半球光（对比用） |
| `ibl.diffuse` | 0.75 | 漫反射环境光倍数，再乘人定的 `light.ambient_intensity`。0.75 时阴影面亮度和改前相同 |
| `ibl.specular` | 1.0 | 镜面环境光倍数 |
| `ibl.saturation` | 0.5 | 环境光饱和度（只作用于照明） |
| `ibl.ground_bounce` | 1.0 | IBL 源图下半球（地面）亮度倍数 |
| `ibl.sky_size`、`ibl.prefilter_samples` | 512、512 | 天空盒边长、预滤波样本数 |
| `ibl.test_spheres` | 0 | 车前方两排测试球（上排金属、下排非金属，粗糙度 0 → 1） |
| `sky.blend_pow` | 0.15 | 天空渐变：越小越快到天顶的深蓝 |
| `sky.sun_disk`、`sky.sun_size` | 30、0.8° | 太阳圆盘亮度、角半径（只给眼睛看） |
| `sky.glow`、`sky.glow_pow` | 0.6、64 | 太阳光晕亮度、集中程度 |
| `boxview.ibl`、`boxview.ibl_specular` | 1、1.0 | 箱内环境图开关、镜面倍数 |
| `boxview.env_soft_mm`、`boxview.env_size` | 20、128 | 箱口边缘模糊宽度、箱内环境图边长 |

## 6. 局限与可能的改进

- **环境图只有天空**：车漆里映出的是天空，即使旁边是一栋楼；楼的阴影里天光也照样很亮（没有遮挡）。要反射探针、屏幕空间反射或环境光遮蔽（SSAO）才能解决，都不做。
- **split-sum 的 N = V = R 假设**：掠射角看光滑表面时，真实的反射波瓣会被拉长，预滤波图给的是「正对着看」的形状，倒影会显得偏圆、偏短。
- **太阳固定**：没有昼夜变化，天空参数只在 tuning 改时重烘。
- **箱内环境图是解析模型**：箱壁一个亮度、箱口一个亮度，没有箱内物体（碗、薯条）互相的反射。
- 白瓷碗是非金属（F0 = 4%），箱口在碗上的倒影很弱，几乎看不出；铝箔（金属）上才明显，留给材质卡。

## 7. 参考文献

- Brian Karis, *Real Shading in Unreal Engine 4*, SIGGRAPH 2013 Course（split-sum、IBL 的 k = α/2）
- Mark Colbert, Jaroslav Křivánek, *GPU-Based Importance Sampling*, GPU Gems 3, Ch. 20, 2007（按 pdf 选 mip）
- Joey de Vries, *LearnOpenGL — PBR: IBL*（辐照度图和预滤波图的标准写法）
- Brian Karis, *Physically Based Shading on Mobile*, 2014（T019 用的解析拟合，单元测试的对照）
