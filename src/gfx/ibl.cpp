#include "gfx/ibl.h"

#include <glad/gl.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "gfx/framebuffer.h"

namespace gfx {
namespace {
constexpr float kPi = 3.14159265358979f;
}  // namespace

// ================= 纯函数 =================

glm::vec3 cubeFaceDir(int face, float u, float v) {
    // GL 规范：每个面的 (s, t) 和方向的对应关系，见 shaders/common/ibl.glsl 的同名函数
    const float s = u * 2.0f - 1.0f, t = v * 2.0f - 1.0f;
    switch (face) {
        case 0: return {1.0f, -t, -s};
        case 1: return {-1.0f, -t, s};
        case 2: return {s, 1.0f, t};
        case 3: return {s, -1.0f, -t};
        case 4: return {s, -t, 1.0f};
        default: return {-s, -t, -1.0f};
    }
}

void cubeFaceOf(const glm::vec3& d, int& face, float& u, float& v) {
    // GL 规范 8.13 节的表：选绝对值最大的分量 ma，(sc, tc) 按面取，s = (sc/|ma| + 1)/2
    const float ax = std::abs(d.x), ay = std::abs(d.y), az = std::abs(d.z);
    float sc = 0.0f, tc = 0.0f, ma = 1.0f;
    if (ax >= ay && ax >= az) {
        face = d.x > 0 ? 0 : 1;
        ma = ax;
        sc = d.x > 0 ? -d.z : d.z;
        tc = -d.y;
    } else if (ay >= az) {
        face = d.y > 0 ? 2 : 3;
        ma = ay;
        sc = d.x;
        tc = d.y > 0 ? d.z : -d.z;
    } else {
        face = d.z > 0 ? 4 : 5;
        ma = az;
        sc = d.z > 0 ? d.x : -d.x;
        tc = -d.y;
    }
    u = 0.5f * (sc / ma + 1.0f);
    v = 0.5f * (tc / ma + 1.0f);
}

glm::vec2 hammersley(uint32_t i, uint32_t n) {
    // 二进制位倒过来（radical inverse，以 2 为底）
    uint32_t b = i;
    b = (b << 16u) | (b >> 16u);
    b = ((b & 0x55555555u) << 1u) | ((b & 0xAAAAAAAAu) >> 1u);
    b = ((b & 0x33333333u) << 2u) | ((b & 0xCCCCCCCCu) >> 2u);
    b = ((b & 0x0F0F0F0Fu) << 4u) | ((b & 0xF0F0F0F0u) >> 4u);
    b = ((b & 0x00FF00FFu) << 8u) | ((b & 0xFF00FF00u) >> 8u);
    return {static_cast<float>(i) / static_cast<float>(n), static_cast<float>(b) * 2.3283064365386963e-10f};
}

glm::vec3 importanceSampleGgx(const glm::vec2& xi, const glm::vec3& N, float roughness) {
    const float a = roughness * roughness;
    const float phi = 2.0f * kPi * xi.x;
    const float cosT = std::sqrt((1.0f - xi.y) / (1.0f + (a * a - 1.0f) * xi.y));
    const float sinT = std::sqrt(std::max(0.0f, 1.0f - cosT * cosT));
    const glm::vec3 h(std::cos(phi) * sinT, std::sin(phi) * sinT, cosT);
    const glm::vec3 up = std::abs(N.z) < 0.999f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
    const glm::vec3 tx = glm::normalize(glm::cross(up, N));
    const glm::vec3 ty = glm::cross(N, tx);
    return glm::normalize(tx * h.x + ty * h.y + N * h.z);
}

glm::vec2 integrateBrdf(float NdotV, float roughness, int samples) {
    // 和 shaders/ibl/brdf_lut.frag 一样：样本权重 G·(v·h)/((n·h)(n·v))，k = α/2
    NdotV = std::max(NdotV, 1e-3f);
    const glm::vec3 V(std::sqrt(1.0f - NdotV * NdotV), 0.0f, NdotV), N(0, 0, 1);
    const float k = roughness * roughness / 2.0f;
    auto g1 = [k](float x) { return x / (x * (1.0f - k) + k); };
    float A = 0.0f, B = 0.0f;
    const auto n = static_cast<uint32_t>(samples);
    for (uint32_t i = 0; i < n; ++i) {
        const glm::vec3 H = importanceSampleGgx(hammersley(i, n), N, std::max(roughness, 1e-3f));
        const glm::vec3 L = glm::normalize(2.0f * glm::dot(V, H) * H - V);
        const float NdotL = std::max(L.z, 0.0f), NdotH = std::max(H.z, 0.0f), VdotH = std::max(glm::dot(V, H), 0.0f);
        if (NdotL > 0.0f) {
            const float gVis = g1(NdotV) * g1(NdotL) * VdotH / (NdotH * NdotV);
            const float Fc = std::pow(1.0f - VdotH, 5.0f);
            A += (1.0f - Fc) * gVis;
            B += Fc * gVis;
        }
    }
    return {A / static_cast<float>(n), B / static_cast<float>(n)};
}

glm::vec2 envBrdfApprox(float roughness, float NdotV) {
    const glm::vec4 c0(-1.0f, -0.0275f, -0.572f, 0.022f), c1(1.0f, 0.0425f, 1.04f, -0.04f);
    const glm::vec4 r = roughness * c0 + c1;
    const float a004 = std::min(r.x * r.x, std::exp2(-9.28f * NdotV)) * r.x + r.y;
    return glm::vec2(-1.04f, 1.04f) * a004 + glm::vec2(r.z, r.w);
}

float openingFraction(const glm::vec3& origin, float half, float top, int n) {
    // 余弦加权地在上半球取方向（pdf = cosθ/π），穿过箱口的比例就是 ∫_箱口 cosθ dω / π
    int hits = 0;
    for (int i = 0; i < n; ++i) {
        const glm::vec2 xi = hammersley(static_cast<uint32_t>(i), static_cast<uint32_t>(n));
        const float phi = 2.0f * kPi * xi.x;
        const float cosT = std::sqrt(1.0f - xi.y), sinT = std::sqrt(xi.y);
        const glm::vec3 d(sinT * std::cos(phi), cosT, sinT * std::sin(phi));
        if (d.y <= 1e-4f) continue;
        const float t = (top - origin.y) / d.y;
        const float hx = origin.x + t * d.x, hz = origin.z + t * d.z;
        if (std::abs(hx) < half && std::abs(hz) < half) ++hits;
    }
    return static_cast<float>(hits) / static_cast<float>(n);
}

// ================= GL =================

CubeMap::~CubeMap() {
    if (m_tex) glDeleteTextures(1, &m_tex);
}

bool CubeMap::ensure(int size, int mips) {
    if (size <= 0 || mips <= 0) return false;
    if (m_tex && size == m_size && mips == m_mips) return true;
    if (m_tex) glDeleteTextures(1, &m_tex);
    // 相邻两个面在边上无缝过滤（否则模糊的 mip 上能看到立方体的棱）。全局开关，开一次就行
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    glCreateTextures(GL_TEXTURE_CUBE_MAP, 1, &m_tex);
    glTextureStorage2D(m_tex, mips, GL_RGBA16F, size, size);
    glTextureParameteri(m_tex, GL_TEXTURE_MIN_FILTER, mips > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTextureParameteri(m_tex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    m_size = size;
    m_mips = mips;
    return true;
}

void CubeMap::generateMips() const {
    if (m_tex && m_mips > 1) glGenerateTextureMipmap(m_tex);
}

namespace {
unsigned bakeFbo() {
    static unsigned fbo = 0;  // 程序结束时随 GL 上下文一起释放
    if (!fbo) glCreateFramebuffers(1, &fbo);
    return fbo;
}
unsigned emptyVao() {
    static unsigned vao = 0;
    if (!vao) glCreateVertexArrays(1, &vao);
    return vao;
}
// 全屏三角形画进 fbo 上已经挂好的那张图
void drawFullscreen(int w, int h) {
    glBindFramebuffer(GL_FRAMEBUFFER, bakeFbo());
    glViewport(0, 0, w, h);
    glBindVertexArray(emptyVao());
    glDrawArrays(GL_TRIANGLES, 0, 3);
}
}  // namespace

void renderToCube(const CubeMap& cube, int mip, Shader& sh, const std::function<void(Shader&, int)>& perFace) {
    if (!cube.texture() || !sh.loaded()) return;
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    const int size = std::max(1, cube.size() >> mip);
    sh.use();
    for (int face = 0; face < 6; ++face) {
        // 把 cubemap 的第 face 个面（第 mip 级）挂到 FBO 的颜色附件上，当成一张普通的 2D 画布来画
        glNamedFramebufferTextureLayer(bakeFbo(), GL_COLOR_ATTACHMENT0, cube.texture(), mip, face);
        perFace(sh, face);
        drawFullscreen(size, size);
    }
}

Ibl::~Ibl() {
    if (m_lut) glDeleteTextures(1, &m_lut);
}

bool Ibl::loadShaders() {
    if (!m_shadersTried) {
        m_shadersTried = true;
        m_irrShader.load("shaders/sky.vert", "shaders/ibl/irradiance.frag");
        m_preShader.load("shaders/sky.vert", "shaders/ibl/prefilter.frag");
        m_lutShader.load("shaders/sky.vert", "shaders/ibl/brdf_lut.frag");
    }
    return m_irrShader.loaded() && m_preShader.loaded() && m_lutShader.loaded();
}

bool Ibl::build(const CubeMap& source, const Sizes& sz, const char* name) {
    if (!source.texture() || !loadShaders()) return false;
    glFinish();  // 计时只算这一次预计算
    const auto t0 = std::chrono::steady_clock::now();

    // ① 辐照度图：源图从 mip log2(源边长 / 32) 取（约 3°一个纹素，和 0.05 rad 的步长相当）
    m_irradiance.ensure(sz.irradiance, 1);
    glBindTextureUnit(0, source.texture());
    const float srcLod = std::max(0.0f, std::log2(static_cast<float>(source.size()) / 32.0f));
    renderToCube(m_irradiance, 0, m_irrShader, [&](Shader& sh, int face) {
        sh.set("uFace", static_cast<float>(face));
        sh.set("uSourceLod", std::min(srcLod, static_cast<float>(source.mips() - 1)));
        sh.set("uStep", 0.05f);
    });

    // ② 预滤波环境图：mip k 对应粗糙度 k / (级数 − 1)
    m_prefilter.ensure(sz.prefilter, sz.prefilterMips);
    for (int mip = 0; mip < sz.prefilterMips; ++mip) {
        const float rough = sz.prefilterMips > 1 ? static_cast<float>(mip) / static_cast<float>(sz.prefilterMips - 1) : 0.0f;
        renderToCube(m_prefilter, mip, m_preShader, [&](Shader& sh, int face) {
            sh.set("uFace", static_cast<float>(face));
            sh.set("uRoughness", rough);
            sh.set("uSourceSize", static_cast<float>(source.size()));
            sh.set("uSamples", static_cast<float>(sz.samples));
        });
    }

    // ③ BRDF LUT：和环境无关，只算一次
    bool lutNew = false;
    if (!m_lut) {
        lutNew = true;
        glCreateTextures(GL_TEXTURE_2D, 1, &m_lut);
        glTextureStorage2D(m_lut, 1, GL_RG16F, sz.lut, sz.lut);
        glTextureParameteri(m_lut, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(m_lut, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(m_lut, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(m_lut, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glNamedFramebufferTexture(bakeFbo(), GL_COLOR_ATTACHMENT0, m_lut, 0);
        m_lutShader.use();
        m_lutShader.set("uSamples", static_cast<float>(sz.lutSamples));
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
        drawFullscreen(sz.lut, sz.lut);
    }
    glFinish();
    m_lastMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    // 读回辐照度图 +Y、−Y 面中心（朝上、朝下的面收到的环境光），打进日志，对亮度时用
    const int c = sz.irradiance / 2;
    float px[4] = {};
    glGetTextureSubImage(m_irradiance.texture(), 0, c, c, 2, 1, 1, 1, GL_RGBA, GL_FLOAT, sizeof(px), px);
    m_irrUp = {px[0], px[1], px[2]};
    glGetTextureSubImage(m_irradiance.texture(), 0, c, c, 3, 1, 1, 1, GL_RGBA, GL_FLOAT, sizeof(px), px);
    m_irrDown = {px[0], px[1], px[2]};
    std::fprintf(stderr,
                 "[INFO] IBL（%s）：预计算 %.1f ms（辐照度 %d²、预滤波 %d² × %d 级 × %d 样本%s）；"
                 "朝上的面 E/π = (%.3f, %.3f, %.3f)，朝下 (%.3f, %.3f, %.3f)\n",
                 name, m_lastMs, sz.irradiance, sz.prefilter, sz.prefilterMips, sz.samples,
                 lutNew ? "，含 BRDF LUT" : "", m_irrUp.x, m_irrUp.y, m_irrUp.z, m_irrDown.x, m_irrDown.y, m_irrDown.z);

    // BRDF LUT 自检：GPU 算的表和 CPU 版 integrateBrdf 在几个点上对照（半精度存储，误差应在 0.5% 以内）
    if (lutNew) {
        std::vector<float> lut(static_cast<size_t>(sz.lut) * sz.lut * 2);
        glGetTextureImage(m_lut, 0, GL_RG, GL_FLOAT, static_cast<GLsizei>(lut.size() * sizeof(float)), lut.data());
        float maxErr = 0.0f;
        for (int j : {8, 64, 128, 200, 250})
            for (int i : {4, 32, 128, 220}) {
                const float nv = (static_cast<float>(i) + 0.5f) / static_cast<float>(sz.lut);
                const float r = (static_cast<float>(j) + 0.5f) / static_cast<float>(sz.lut);
                const glm::vec2 ref = integrateBrdf(nv, r, sz.lutSamples);
                const size_t k = (static_cast<size_t>(j) * sz.lut + i) * 2;
                maxErr = std::max({maxErr, std::abs(lut[k] - ref.x), std::abs(lut[k + 1] - ref.y)});
            }
        std::fprintf(stderr, "[INFO] BRDF LUT 自检：20 个点和 CPU 版对照，最大绝对误差 %.4f\n", maxErr);
    }
    m_ready = true;
    return true;
}

void Ibl::bind() const {
    glBindTextureUnit(kIrradianceUnit, m_irradiance.texture());
    glBindTextureUnit(kPrefilterUnit, m_prefilter.texture());
    glBindTextureUnit(kBrdfLutUnit, m_lut);
}

void setIblUniforms(Shader& sh, const IblUniforms& u) {
    sh.set("uIblOn", u.on ? 1.0f : 0.0f);
    sh.set("uIblDiffuse", u.diffuse);
    sh.set("uIblSpecular", u.specular);
    sh.set("uIblSaturation", u.saturation);
    sh.set("uIblMaxMip", u.maxMip);
}

void bindIblTextures(const Ibl* ibl) {
    if (ibl && ibl->ready()) {
        ibl->bind();
        return;
    }
    // 占位：1×1 的黑色 cubemap 和 LUT（程序结束时随 GL 上下文一起释放）
    static unsigned cube = 0, lut = 0;
    if (!cube) {
        const float zero[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        glCreateTextures(GL_TEXTURE_CUBE_MAP, 1, &cube);
        glTextureStorage2D(cube, 1, GL_RGBA16F, 1, 1);
        for (int f = 0; f < 6; ++f) glTextureSubImage3D(cube, 0, 0, 0, f, 1, 1, 1, GL_RGBA, GL_FLOAT, zero);
        glCreateTextures(GL_TEXTURE_2D, 1, &lut);
        glTextureStorage2D(lut, 1, GL_RG16F, 1, 1);
        glTextureSubImage2D(lut, 0, 0, 0, 1, 1, GL_RG, GL_FLOAT, zero);
        // 默认的缩小过滤要用 mip，只有 1 级时纹理「不完整」，采样结果未定义 → 改成不用 mip
        for (unsigned t : {cube, lut}) glTextureParameteri(t, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    }
    glBindTextureUnit(kIrradianceUnit, cube);
    glBindTextureUnit(kPrefilterUnit, cube);
    glBindTextureUnit(kBrdfLutUnit, lut);
}

}  // namespace gfx
