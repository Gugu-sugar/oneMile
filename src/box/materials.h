#pragma once
#include <complex>
#include <cstdint>
#include <vector>

#include "gfx/texture.h"

// 箱内材质的程序化贴图（T023）。纯 CPU、无 GL、带种子：同一种子逐字节相同（A6），能写单元测试。
//
// 所有图都在「周期域」里生成：把贴图看成甜甜圈表面（左边接右边、上边接下边），
// 噪声的格点坐标按周期取模，所以平铺时接缝处是连续的，看不出拼接。
//
// 输出和 CC0 素材（assets/textures/）同一套约定，着色器不用区分来源：
//   albedo：RGB 3 通道，sRGB（可以为空：铝箔的颜色由着色器直接给铝的 F0）
//   normal：RGB 3 通道，线性，切线空间法线 n 编码成 (n·0.5 + 0.5)·255；OpenGL 约定，G 朝 +v（纹理坐标向上）
//   roughness：1 通道，线性，0..255 ↦ 粗糙度 0..1
// 图像的第 0 行对应纹理坐标 v = 0（和上传到 GL 时一致）。
namespace box::materials {

struct MaterialImages {
    gfx::Image albedo, normal, roughness;
};

// ---- 基础噪声（周期域，坐标以「格」为单位）----
// 值噪声：整数格点上放随机数，格子内部用 smoothstep 插值。周期 px × py 个格。返回 0..1
float valueNoise(float x, float y, int px, int py, uint32_t seed);
// 分形噪声（fBm）：octaves 层值噪声叠加，每层频率 ×2、振幅 ×0.5（周期也 ×2，仍然无缝）。返回约 0..1
float fbm(float x, float y, int px, int py, int octaves, uint32_t seed);

// 铝箔的高度场：size × size，周期，值的单位是「贴图宽度」（u 从 0 到 1 时高度变化多少）
std::vector<float> foilHeight(int size, uint32_t seed);
// 由周期高度场求法线贴图：中心差分得到 ∂h/∂u、∂h/∂v，n = normalize(−s·∂h/∂u, −s·∂h/∂v, 1)
gfx::Image heightToNormal(const std::vector<float>& h, int size, float strength);

MaterialImages makeFoil(int size, uint32_t seed);       // 皱铝箔：法线 + 粗糙度（无 albedo）
MaterialImages makePorcelain(int size, uint32_t seed);  // 瓷釉：近白、极弱的「橘皮」起伏、很光滑
MaterialImages makePaper(int size, uint32_t seed);      // 纸：沿一个方向拉长的纤维，哑光
MaterialImages makeFries(int size, uint32_t seed);      // 薯条表面：沿长度（v）方向的竖纹 + 小坑，略油

// ---- 保温袋铝膜（T023 第二版：照人给的两张参考图做纹理分析，拟合出下面这组参数，docs/algorithms/materials.md §2.3）----
// 二维 FFT（基 2，size 必须是 2 的幂），原地，行优先。inverse 时结果除以 size²。
void fft2d(std::vector<std::complex<double>>& a, int size, bool inverse);

// 所有长度单位 mm。默认值是从参考图拟合来的（换算比例：参考图 2 的袋子宽 25 cm ≈ 715 像素）。
struct BagFoilParams {
    float texMm = 250.0f;          // 一张贴图的边长对应多少 mm（= boxmat.foil_tile × 1000）
    float ribMm = 3.0f;            // 竖肋的周期
    float ribBandwidth = 0.03f;    // 肋的频率相对带宽 σ/f0：越小越整齐（0.03 ≈ 几乎严格周期）
    float ribLongMm = 15.0f;       // 长纹沿肋方向的相关长度（一道肋大约多长才断、才走样）
    float ribShortMm = 1.0f;       // 短纹（碎虫状）沿肋方向的相关长度
    float ribLongShare = 0.83f;    // 肋纹里长纹占的能量比例
    float ribSlope = 0.30f;        // 肋纹的 RMS 坡度（tan）
    float speckMm = 0.8f;          // 麻点（细碎的各向同性小皱）的相关长度
    float speckSlope = 0.45f;      // 麻点的 RMS 坡度（麻点 : 肋 = 1.5 : 1 时，闭环拟合出的麻点占比 0.43 = 参考图）
    float waveMm = 12.0f;          // 大褶皱（横向的一条条鼓包）沿竖直方向的相关长度；横向是它的 3 倍
    float waveSlope = 0.06f;       // 大褶皱的 RMS 坡度
    float roughness = 0.30f;       // 底子的粗糙度（贴图分辨率以下的微观起伏）
    bool operator==(const BagFoilParams&) const = default;
};

// 随机相位频谱合成：三种成分各给一个功率谱（高斯「瓣」），振幅 = √功率谱、相位随机（带种子），
// 逆 FFT 得到高度场；坡度在频域里求（乘 i·2πf），再各自缩放到目标 RMS 坡度后相加。
// 输出法线 + 粗糙度（无 albedo）。周期域上的 DFT 天然无缝平铺。
MaterialImages makeBagFoil(int size, uint32_t seed, const BagFoilParams& p);

// 「粗糙度 mip 链」（法线贴图的反走样）：远处一个像素盖住很多个纹素，GPU 把法线平均掉，褶皱造成的高光
// 散开就丢了 → 远看反而像镜子。把每一级 mip 覆盖范围内的坡度方差加进粗糙度：α_k² = 平均(α²) + Var(sx) + Var(sy)
// （α = 粗糙度²，GGX 约定）。返回第 1 级起的各级（第 0 级就是原图）。normalStrength 与着色器的 uNormalStrength 一致。
std::vector<gfx::Image> roughnessMips(const gfx::Image& normal, const gfx::Image& roughness, float normalStrength);

}  // namespace box::materials
