# 湿痕与溢出预警（T008）

> 代码：`src/box/stain.{h,cpp}`（纯逻辑）、`src/box/stain_gl.{h,cpp}`（累积纹理）、`shaders/stain_splat.*`、`shaders/box_floor.frag`、`shaders/warn_border.*`。

## 1. 数据流

```
SoupSwe 的溢出事件（碗沿位置、体积、流速）
        │  Stain::deposit：平抛算落点
        ├─→ 64² CPU 统计网格 → CSV、单元测试（与帧率无关）
        └─→ 待画队列 → StainGL::apply → 512² R16F 累积纹理 → box_floor.frag 着色
```

GPU 纹理在渲染时才更新，更新时机取决于帧率，所以不能拿它出统计量。CPU 网格用同一组斑点累积，保证回放的 CSV 逐字节可复现。

## 2. 落点：等效重力下的平抛

在箱子坐标系里，汤从碗沿以径向速度 u 流出，下落高度 H（碗沿到箱底）：

- 下落时间：t = √(2H / |g_y|)，|g_y| 下限取 1 m/s²，防止接近失重时 t 发散
- 落点：p = p₀ + u·t + ½·g_h·t²，g_h 是等效重力的水平分量
- 落地水平速度：v = u + g_h·t

刹车时 g_eff 朝前（-z），汤向前飘；左转时 g_eff 朝右（+x），汤向右飘。落点限制在碗脚之外、箱壁之内。

流出方向用碗沿的径向，不用高度场管道的方向。管道只有 x、z 两个方向，直接使用时斜 45° 处的流出会分成两瓣。

简化：不模拟汤沿碗外壁流下，也不模拟落到纸盒或薯条上。

## 3. 高斯斑点

每个溢出事件在落点累加一块椭圆高斯斑点，纹素值是液膜厚度：

w(a, b) = V / (2π·σ_a·σ_b) · exp(−a²/(2σ_a²) − b²/(2σ_b²))

- V：这次流出的体积；a、b：沿落地速度方向和垂直方向的距离
- σ_b = `stain.sigma_mm`，σ_a = σ_b·(1 + `stain.stretch`·|v|)
- 全平面积分等于 V，所以液膜体积守恒

GPU 端开加法混合（`glBlendFunc(GL_ONE, GL_ONE)`），只增不减是这种写法自带的性质。同一个 4 mm 小格子里的斑点先合并再画：队列长度有上限，也减少 R16F 累加小量时的舍入损失。

## 4. 箱底着色

湿度 = 1 − exp(−w / `stain.saturate_mm`)。湿度越高：

- albedo 乘 `stain.darken` 变暗，并混入 `stain.tint` 比例的汤色
- 增加一块 Blinn-Phong 高光（`stain.gloss`、`stain.shininess`），表现水膜更光滑

W4 换 PBR 时，这两项分别对应 albedo 和 roughness。

## 5. 溢出预警

输入：液面最高点到碗沿的距离 gap（排除水深小于 `warn.film_mm` 的薄膜）。

| 状态 | 条件 |
|---|---|
| 亮起 | gap < `warn.gap_mm` |
| 解除 | gap > `warn.gap_mm` + `warn.release_mm`，且距离最后一次危险至少 `warn.hold_s` |

迟滞和最短持续时间防止液面在阈值附近来回晃时边框闪烁。边框强度用一阶低通渐入渐出，写成精确指数形式，结果与步长无关。

## 6. 实测

| 检查 | 结果 |
|---|---|
| CSV 统计量 vs 汤损失 | `stain.volume_ml` 与 `soup.volume_ml` 的减少量相等（41.40 mL） |
| GPU 纹理读回 vs 实际洒出 | 41.01 / 41.40 mL（−1.0%），1.76 / 1.77 mL（−0.5%），69.32 / 71.91 mL（−3.6%） |

差值来自斑点超出箱底的部分、3.5σ 截断和 R16F 舍入。
