# 算法说明（答辩用）

每实现一个核心算法，就在这里加一篇，结构如下：

1. **解决什么问题**：对应 design.md 里的哪条需求
2. **原理与公式**：符号含义和单位
3. **离散化与实现**：时间步长、稳定性条件、边界处理
4. **代码位置**：`文件:行号`，列出关键函数
5. **参数**：tuning.json 里对应的项，以及它们对效果的影响
6. **局限与可能的改进**：答辩时可能被问到的点
7. **参考文献**

## 计划中的篇目
- [x] [vehicle-bicycle.md](vehicle-bicycle.md) —— 电瓶车运动学模型、倾角与 BoxInput（T003）
- [x] [soup-v0.md](soup-v0.md) —— 汤 v0：平面汤面、阻尼弹簧晃动、体积闭式解与堰流溢出（T005）
- [x] [soup-shallow-water.md](soup-shallow-water.md) —— 汤 v1：高度场、虚拟管道法浅水方程、稳定条件、溢出、解析解对照（T006）
- [x] [stain.md](stain.md) —— 湿痕：落点、高斯斑点、累积纹理；溢出预警的迟滞（T008）
- [x] [splash.md](splash.md) —— 飞溅粒子：为什么空中是液团（Rayleigh–Plateau 量级估算）、非惯性系里的精确抛体、落地时刻的稳定求根、碰撞、落地摊开（Clanet）和按体积溅起、按碗沿扇区攒额度出团（对数均匀的大小）、体积账本、实例化公告板上抠出会晃的液团轮廓（Rayleigh 振动模态）（T022、D085）
- [x] [materials.md](materials.md) —— 箱内材质：贴图与 sRGB / 线性格式、mipmap、周期域程序化噪声（值噪声、fBm、Voronoi 皱铝箔）、高度 → 法线、三平面映射与 whiteout 法线混合、金属 F0、湿痕汤膜（T023）
- [x] [bspline-containers.md](bspline-containers.md) —— B 样条曲线和张量积曲面（Cox–de Boor、夹紧 / 周期节点、C² 连续、凸包）、裁出来的前低后高桶口、柱坐标半径表的一阶距离（壳 = |d + t/2| − t/2，棱上取 √(a² + b²)）、竖插摆法、B 样条剖面旋转体（拐角圆角控制点）、液滴和容器（T024）
- [ ] box-frame-gravity.md —— 非惯性系与等效重力
- [ ] fries-rigid-body.md —— 胶囊刚体与序列冲量
- [ ] liquid-shading.md —— 液体表面着色（Fresnel、折射、Beer–Lambert）
- [x] [pbr-tonemap.md](pbr-tonemap.md) —— 线性空间与 sRGB、Cook-Torrance（GGX + Smith + Schlick）、半球环境光 + 环境 BRDF 拟合、HDR 画布、ACES 色调映射（T019）
- [ ] pbr-ibl.md —— IBL：天空 cubemap、辐照度图、预滤波环境图、BRDF LUT（T020）
- [x] [shadow-mapping.md](shadow-mapping.md) —— 阴影映射：方向光正交投影、自阴影与法线 / 深度偏移、PCF、纹素对齐防闪、只挡直射项；城市一张跟随玩家的 4096² 图、箱内一张 2048² 图（T021）
- [x] [collision.md](collision.md) —— 车的碰撞：分离轴测试、推出、判轻重、冲击脉冲、推车挪位（T011）；和汽车相撞的冲量法、切向摩擦、滑行（T016）
- [x] [car-following.md](car-following.md) —— 车流：车道图、IDM 跟车、黄灯决策、路口避让、对玩家的反应（T016）；骑手和汽车谁让谁（T018 §10）
- [x] [city-procedural.md](city-procedural.md) —— 程序化城市（PCG32、点线面体布局）、实例化、视锥剔除、地面的深度冲突（T010）
- [x] [hierarchical-animation.md](hierarchical-animation.md) —— 层级模型（矩阵连乘）、Catmull-Rom 关键帧、按骑过的距离驱动蹬车、两段式 IK 生成关键帧、扭头、撑地伸腿（T018）
- [x] [lod.md](lod.md) —— 细节层次：透视下像素大小 ∝ 1/d、骑手三档 / 汽车两档、迟滞选档、实例化下 draw call 不变多、dream car 粗档（T018 阶段 ③）
- [x] [navigation.md](navigation.md) —— 导航：路网上的距离场（反向 Dijkstra）、掉头惩罚、转向分类、抽起点和目的地（T013）
- [x] [sealed-liquid.md](sealed-liquid.md) —— 有盖液体（可乐、酸辣粉）：圆柱一阶晃动模态的平面模型、小孔出流（Torricelli）、漏液进湿痕；盘子的旋转截面有向距离（煎饺用）（T026）

- [x] [splash-aplus.md](splash-aplus.md) —— 连续采样、质量加权邻域与 SSFR 管线、实测限制（T022a）。
