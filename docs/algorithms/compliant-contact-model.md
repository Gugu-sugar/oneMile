# 柔性接触模型（人提出，2026-11-18 存档）

> 状态：**存档备用，T007 不实现**。人的指示：「你把我的模型记着，先按你的来做」。
> T007 的薯条用刚体 + 恢复系数。以后要做软而有弹性的餐品（比如整颗包菜、面包、包子），或者薯条的弹跳观感不够时，从这里接着做。
> 分析数据见 [T007 卡「颠飞机制 · 补充分析」](../tasks/T007-fries-v0.md)，脚本在 `out/t007_bounce/`（不进 git）。

## 人的判断

车篮里放一颗包菜，过减速带时会被颠得很高。物体有惯性、有弹性：颠起来的时候箱底对物体的总冲量很大，分离时物体向上的速度大于箱体的速度；再叠加车架往下拽的因素，两者就分离了。

## 模型原文（人写的，一字未改）

```python
import math

# 单位：米、秒、千克
g = 9.81
m = 0.30
r = 0.05
k = 20000.0       # N/m
d = 0.50          # s/m
dt = 0.00025     # 物理步长，独立于画面刷新率


def basket(t):
    """返回篮底高度和竖直速度。"""
    start = 0.20
    duration = 0.10
    height = 0.03

    u = (t - start) / duration
    if not 0.0 < u < 1.0:
        return 0.0, 0.0

    s = math.sin(math.pi * u)
    c = math.cos(math.pi * u)

    b = height * s**4
    vb = 4 * height * math.pi / duration * s**3 * c
    return b, vb


def step(y, v, b, vb, h):
    compression = max(0.0, b + r - y)
    compression_rate = vb - v

    normal_force = (
        k * compression
        * max(0.0, 1.0 + d * compression_rate)
    )

    acceleration = normal_force / m - g

    # 半隐式欧拉：先更新速度，再更新位置
    v += acceleration * h
    y += v * h

    return y, v


# 从静态平衡开始，避免一开场就凭空下落、振动
b0, _ = basket(0.0)
y = b0 + r - m * g / k
v = 0.0

trajectory = []

for i in range(round(1.2 / dt)):
    t = i * dt
    b, vb = basket(t)
    y, v = step(y, v, b, vb, dt)

    trajectory.append((t + dt, y, v))
```

## 人给的参考资料

- Chastaing, Bertin, Géminard, *Dynamics of the bouncing ball*：<https://arxiv.org/abs/1405.3482>
- Ronsse, Sepulchre, *Feedback control of impact dynamics: the bouncing ball revisited*：<https://orbi.uliege.be/bitstream/2268/78636/1/32_feedback%20control%20of%20impact%20dynamics%20the%20bouncing%20ball%20revisited.pdf>
- Drake 文档，Compliant Contact：<https://drake.mit.edu/doxygen_cxx/group__compliant__contact.html>

## 这个模型的要点

- 接触力是线性 Hunt–Crossley：N = k·δ₊·(1 + d·δ̇)₊。δ 是压缩量，δ̇ 是压缩速度，(a)₊ = max(0, a)。
- 恢复系数和 k、m 无关，只取决于 d 和撞击速度 v：d·v − ln(1 + d·v) = −x − ln(1 − x)，其中 x = d·v_out，e = v_out / v。
- 分离时的相对速度不会超过 1/d。
- 接触周期 Tc = 2π√(m/k)。人的参数下 Tc = 24 ms。箱底运动的时间尺度接近或短于 Tc 时，弹性才明显起作用。

## 将来要实现时注意

- 步长：接触周期要比物理步长大得多。游戏的箱内子步是 240 Hz（4.17 ms），人的参数（Tc = 24 ms）每周期不到 6 步，要么单独细分子步，要么用隐式积分。
- 模型里的箱底轨迹最大下拉 12 g，比减速带模型算出的箱子下拉（约 4 g）狠得多，做对比时要换成真实的箱子运动。
