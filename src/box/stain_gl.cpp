#include "box/stain_gl.h"

#include <glad/gl.h>

namespace box {
namespace {
constexpr float kPi = 3.14159265358979f;
}

StainGL::~StainGL() {
    if (m_fbo) glDeleteFramebuffers(1, &m_fbo);
    if (m_tex) glDeleteTextures(1, &m_tex);
    if (m_flowTex) glDeleteTextures(1, &m_flowTex);
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
}

bool StainGL::ensureResources() {
    if (m_tried) return m_fbo != 0 && m_splat.loaded();
    m_tried = true;
    m_splat.load("shaders/stain_splat.vert", "shaders/stain_splat.frag");
    glCreateVertexArrays(1, &m_vao);  // 斑点的四个顶点由 gl_VertexID 算出来，不需要顶点数据

    glCreateTextures(GL_TEXTURE_2D, 1, &m_tex);
    glTextureStorage2D(m_tex, 1, GL_R16F, kSize, kSize);
    glTextureParameteri(m_tex, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(m_tex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glCreateFramebuffers(1, &m_fbo);
    glNamedFramebufferTexture(m_fbo, GL_COLOR_ATTACHMENT0, m_tex, 0);
    const GLfloat zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    glClearNamedFramebufferfv(m_fbo, GL_COLOR, 0, zero);
    if (glCheckNamedFramebufferStatus(m_fbo, GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteFramebuffers(1, &m_fbo);
        m_fbo = 0;
    }
    return m_fbo != 0 && m_splat.loaded();
}

void StainGL::apply(Stain& stain) {
    if (!ensureResources()) {
        stain.clearPending();
        return;
    }
    // R 复位：Stain 换了一代，纹理跟着清空
    if (m_generation != stain.generation()) {
        m_generation = stain.generation();
        const GLfloat zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        glClearNamedFramebufferfv(m_fbo, GL_COLOR, 0, zero);
    }
    if (stain.pending().empty()) return;

    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glViewport(0, 0, kSize, kSize);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);  // 加法混合：纹素 = 已有厚度 + 这块斑点的厚度
    glBlendEquation(GL_FUNC_ADD);

    m_splat.use();
    m_splat.set("uHalfWidth", static_cast<float>(stain.halfWidth()));
    glBindVertexArray(m_vao);
    for (const StainSplat& s : stain.pending()) {
        m_splat.set("uCenter", s.pos);
        m_splat.set("uDir", s.dir);
        m_splat.set("uSigma", glm::vec2(s.sigmaAlong, s.sigmaAcross));
        // 峰值厚度 = V / (2π·σ_沿·σ_横)，公式见 Stain::addToGrid。纹理里存 mm
        m_splat.set("uAmp", s.volume / (2.0f * kPi * s.sigmaAlong * s.sigmaAcross) * 1000.0f);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    }
    glDisable(GL_BLEND);
    stain.clearPending();
}

// T025：流动网格很小（默认 96²），每帧整张重传也只有 72 KB；液膜没变（版本号相同）就跳过。
// RG32F + 线性过滤：r = 水深 mm，g = 箱底起伏 b mm（A 着色用 b + h 的梯度算液面法线）；着色器里双线性插值
void StainGL::uploadFlow(const FloorFilm& film) {
    const int n = film.size();
    if (n <= 0) return;
    if (m_flowTex && m_flowSize != n) {
        glDeleteTextures(1, &m_flowTex);
        m_flowTex = 0;
    }
    if (!m_flowTex) {
        glCreateTextures(GL_TEXTURE_2D, 1, &m_flowTex);
        glTextureStorage2D(m_flowTex, 1, GL_RG32F, n, n);
        glTextureParameteri(m_flowTex, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(m_flowTex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(m_flowTex, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(m_flowTex, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        m_flowSize = n;
        m_flowVersion = ~0u;
    }
    if (film.version() == m_flowVersion) return;
    m_flowVersion = film.version();
    const std::vector<double>& h = film.depth();
    const std::vector<double>& b = film.ground();
    m_flowBuf.resize(2 * h.size());
    for (size_t i = 0; i < h.size(); ++i) {
        m_flowBuf[2 * i] = static_cast<float>(h[i] * 1e3);  // m → mm，和落点纹理同一个单位
        m_flowBuf[2 * i + 1] = static_cast<float>(i < b.size() ? b[i] * 1e3 : 0.0);
    }
    // 第 j 行是 z = (j + ½)Δx − 半宽：纹理的 v 朝 +z，和落点纹理（斑点画在 NDC 里，y = z / 半宽）一致
    glTextureSubImage2D(m_flowTex, 0, 0, 0, n, n, GL_RG, GL_FLOAT, m_flowBuf.data());
}

}  // namespace box
