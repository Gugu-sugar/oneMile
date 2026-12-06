#pragma once
#include <cstdint>
#include <functional>

#include <glm/glm.hpp>

#include "gfx/shader.h"

namespace gfx {

// T020：基于图像的光照（IBL）。原理见 docs/algorithms/ibl-skybox.md。
//
// 课上的环境光是一个常数 ka：不管表面朝哪，都加同样多的光。T019 把它换成了「半球光」（朝上偏天空色、朝下偏地面色）。
// IBL 再进一步：环境 = 一张记录了「每个方向来的光有多亮」的 cubemap（天空盒本身），
// 表面收到的环境光 = 对这张图在半球上的积分。这个积分每帧每像素现算太贵，所以启动时预先算好三张图：
//   ① 辐照度图（漫反射）：每个法线方向 n，半球上的光按 cos 加权求和 / π。32²，很模糊
//   ② 预滤波环境图（镜面）：每个反射方向 R，按 GGX 波瓣模糊后的环境；每级 mip 对应一个粗糙度
//   ③ BRDF LUT：镜面 BRDF 本身的积分，存成 (A, B)，环境镜面 = ② × (F0·A + B)。和环境无关
// 着色时（shaders/common/pbr.glsl）：漫反射 = kd·albedo·①(N)，镜面 = ②(R, 粗糙度) × (F0·③.A + ③.B)。

// 着色器里这三张图固定绑在这些纹理单元（pbr.glsl 的 layout(binding = …)）；5 是阴影图
constexpr int kIrradianceUnit = 6;
constexpr int kPrefilterUnit = 7;
constexpr int kBrdfLutUnit = 8;

// ---- 纯函数（不需要 GL，有单元测试 tests/unit/test_ibl.cpp；和 shaders/common/ibl.glsl 同一套公式）----

// cubemap 第 face 个面上的纹理坐标 (u, v) ∈ [0,1]² → 方向（未归一化）。面的顺序和 GL 一致：+X −X +Y −Y +Z −Z
glm::vec3 cubeFaceDir(int face, float u, float v);
// 反过来：方向 → 面和 (u, v)。按 GL 规范的规则选面（绝对值最大的分量）。cubeFaceDir 的逆
void cubeFaceOf(const glm::vec3& d, int& face, float& u, float& v);
// Hammersley 低差异序列的第 i 个点（共 n 个）
glm::vec2 hammersley(uint32_t i, uint32_t n);
// GGX 重要性采样：按 D(h)·(n·h) 的分布从随机数 xi 生成半程向量 h（以 N 为轴）
glm::vec3 importanceSampleGgx(const glm::vec2& xi, const glm::vec3& N, float roughness);
// split-sum 第二项：∫ BRDF·cos dω = F0·A + B，返回 (A, B)。和 brdf_lut.frag 一样的蒙特卡洛积分
glm::vec2 integrateBrdf(float NdotV, float roughness, int samples);
// Karis 2014 对上面那张表的解析拟合（T019 在没有 LUT 时用的；这里只用来做单元测试的对照）
glm::vec2 envBrdfApprox(float roughness, float NdotV);
// 从 origin 往上看，余弦加权的半球里有多大比例穿过箱口（y = top 平面上 |x|,|z| < half 的正方形）。
// 朝上的面收到的辐照度 / π = f·L_箱口 + (1 − f)·L_箱壁，用它把「朝上的面亮度」反推成箱口的亮度（D081）
float openingFraction(const glm::vec3& origin, float half, float top, int n);

// ---- GL 资源 ----

// 一张 RGBA16F 的 cubemap（可带 mip）
class CubeMap {
public:
    CubeMap() = default;
    ~CubeMap();
    CubeMap(const CubeMap&) = delete;
    CubeMap& operator=(const CubeMap&) = delete;
    // 确保尺寸和 mip 级数（变了就重建）。返回是否可用
    bool ensure(int size, int mips);
    unsigned texture() const { return m_tex; }
    int size() const { return m_size; }
    int mips() const { return m_mips; }
    void generateMips() const;

private:
    unsigned m_tex = 0;
    int m_size = 0, m_mips = 0;
};

// 把 sh（顶点用 sky.vert 的全屏三角形）画进 cube 的第 mip 级的 6 个面。
// 每个面画之前调用 perFace(sh, 面号)，在里面设 uFace 和别的 uniform。会改帧缓冲、视口、深度测试、混合状态，
// 调用方之后要自己绑回原来的画布
void renderToCube(const CubeMap& cube, int mip, Shader& sh, const std::function<void(Shader&, int)>& perFace);

// 从一张源 cubemap（带 mip）预计算 IBL 的三张图
class Ibl {
public:
    struct Sizes {
        int irradiance = 32;     // 辐照度图边长
        int prefilter = 128;     // 预滤波图 mip 0 的边长
        int prefilterMips = 5;   // 粗糙度 0、0.25、0.5、0.75、1
        int lut = 256;           // BRDF LUT 边长
        int samples = 512;       // 预滤波每个纹素的样本数
        int lutSamples = 1024;   // LUT 每个纹素的样本数（只算一次，多给点：掠射角收敛最慢）
    };
    Ibl() = default;
    ~Ibl();
    Ibl(const Ibl&) = delete;
    Ibl& operator=(const Ibl&) = delete;

    // 从 source 重新预计算（source 要已经生成好 mip）。name 只用于日志。返回是否成功。
    // 第一次调用时还会算 BRDF LUT（和环境无关，只算一次），并读回几个纹素和 CPU 版对照（日志打印误差）
    bool build(const CubeMap& source, const Sizes& sizes, const char* name);
    bool ready() const { return m_ready; }
    // 预滤波图最后一级 mip 的编号（着色器里 lod = 粗糙度 × 它）
    float maxMip() const { return static_cast<float>(m_prefilter.mips() - 1); }
    // 绑到 kIrradianceUnit / kPrefilterUnit / kBrdfLutUnit
    void bind() const;
    double lastBuildMs() const { return m_lastMs; }
    // 辐照度图 +Y、−Y 面中心的值（E/π，线性）：朝上、朝下的面收到多少环境光。日志和对亮度用
    glm::vec3 irradianceUp() const { return m_irrUp; }
    glm::vec3 irradianceDown() const { return m_irrDown; }

private:
    bool loadShaders();
    CubeMap m_irradiance, m_prefilter;
    unsigned m_lut = 0;
    Shader m_irrShader, m_preShader, m_lutShader;
    bool m_shadersTried = false, m_ready = false;
    double m_lastMs = 0.0;
    glm::vec3 m_irrUp{0.0f}, m_irrDown{0.0f};
};

// 着色器里 IBL 相关的参数（pbr.glsl 的 uniform）
struct IblUniforms {
    bool on = false;          // false：pbr.glsl 用回 T019 的半球光
    float diffuse = 1.0f;     // 漫反射环境光的倍数
    float specular = 1.0f;    // 镜面环境光的倍数
    float saturation = 1.0f;  // 环境光的饱和度：1 = 原样，0 = 灰（只作用于照明，天空盒本身不受影响）
    float maxMip = 4.0f;      // 预滤波图最后一级 mip
};
// 设置 uniform（调用前 sh.use()）
void setIblUniforms(Shader& sh, const IblUniforms& u);
// 把 ibl 的三张图绑到各自的纹理单元。ibl 为空或没准备好时绑 1×1 的占位纹理（采样器所在单元不能空着）
void bindIblTextures(const Ibl* ibl);

}  // namespace gfx
