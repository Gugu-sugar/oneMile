#include "gfx/shadow.h"

#include <glad/gl.h>

#include <cmath>
#include <cstdio>

#include <glm/gtc/matrix_transform.hpp>

#include "gfx/shader.h"

namespace gfx {

ShadowFrustum directionalShadow(const glm::vec3& lightDir, const glm::vec3& center, float radius, int mapSize,
                                float depthBack, float depthFront) {
    // ① 光的观察矩阵：只要旋转（站在原点、看向 −lightDir，也就是光传播的方向）。
    //    平移放到第 ③ 步的正交投影里做，这样才能按纹素取整。太阳在正上方时 up 不能取 +Y（和视线平行）
    const glm::vec3 L = glm::normalize(lightDir);
    const glm::vec3 up = std::abs(L.y) > 0.99f ? glm::vec3(0.0f, 0.0f, -1.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
    const glm::mat4 view = glm::lookAt(glm::vec3(0.0f), -L, up);

    // ② 中心点变到光空间，x、y 取整到纹素的整数倍（防抖，见头文件）
    const float texel = 2.0f * radius / static_cast<float>(mapSize);
    const glm::vec3 c = glm::vec3(view * glm::vec4(center, 1.0f));
    const float cx = std::floor(c.x / texel) * texel;
    const float cy = std::floor(c.y / texel) * texel;

    // ③ 正交投影。光空间里视线朝 −z：离光源越近 z 越大。
    //    near 平面在 z = c.z + depthBack（往光源那边），far 在 z = c.z − depthFront；
    //    glm::ortho 的 near / far 是「沿 −z 的距离」，所以取负号
    const float zNear = -(c.z + depthBack);
    const float zFar = -(c.z - depthFront);
    const glm::mat4 proj = glm::ortho(cx - radius, cx + radius, cy - radius, cy + radius, zNear, zFar);

    ShadowFrustum f;
    f.viewProj = proj * view;
    f.texelWorld = texel;
    f.depthRange = depthBack + depthFront;
    return f;
}

ShadowMap::~ShadowMap() { destroy(); }

void ShadowMap::destroy() {
    if (m_fbo) glDeleteFramebuffers(1, &m_fbo);
    if (m_tex) glDeleteTextures(1, &m_tex);
    m_fbo = m_tex = 0;
    m_size = 0;
}

bool ShadowMap::begin(int size) {
    if (size <= 0) return false;
    if (!m_fbo || size != m_size) {
        destroy();
        // 32 位浮点深度：正交投影的深度和距离成正比（不像透视那样近处密远处疏），几百米范围内精度约 0.1 mm
        glCreateTextures(GL_TEXTURE_2D, 1, &m_tex);
        glTextureStorage2D(m_tex, 1, GL_DEPTH_COMPONENT32F, size, size);
        // 线性过滤 + 比较模式 = 硬件 PCF：一次采样比较 2×2 个纹素，按双线性权重混合结果
        glTextureParameteri(m_tex, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(m_tex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(m_tex, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTextureParameteri(m_tex, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);  // 自己的深度 ≤ 记录的深度 → 受光（1）
        // 图外：边框深度 1（最远）→ 比较结果永远是「受光」
        glTextureParameteri(m_tex, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
        glTextureParameteri(m_tex, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
        const float border[4] = {1.0f, 1.0f, 1.0f, 1.0f};
        glTextureParameterfv(m_tex, GL_TEXTURE_BORDER_COLOR, border);

        glCreateFramebuffers(1, &m_fbo);
        glNamedFramebufferTexture(m_fbo, GL_DEPTH_ATTACHMENT, m_tex, 0);
        glNamedFramebufferDrawBuffer(m_fbo, GL_NONE);  // 没有颜色附件：只写深度
        glNamedFramebufferReadBuffer(m_fbo, GL_NONE);
        const GLenum status = glCheckNamedFramebufferStatus(m_fbo, GL_FRAMEBUFFER);
        if (status != GL_FRAMEBUFFER_COMPLETE) {
            std::fprintf(stderr, "[WARN] 阴影图 FBO 不完整：0x%X（%d²）\n", status, size);
            destroy();
            return false;
        }
        m_size = size;
    }
    // 画进阴影图时它不能同时绑在要采样的纹理单元上（读写同一张纹理是未定义行为）
    bindShadowTexture(0);
    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glViewport(0, 0, m_size, m_size);
    glDepthMask(GL_TRUE);
    glClear(GL_DEPTH_BUFFER_BIT);
    return true;
}

void bindShadowTexture(unsigned tex) {
    static unsigned dummy = 0;  // 程序结束时随 GL 上下文一起释放
    if (!tex) {
        if (!dummy) {
            glCreateTextures(GL_TEXTURE_2D, 1, &dummy);
            glTextureStorage2D(dummy, 1, GL_DEPTH_COMPONENT32F, 1, 1);
            glTextureParameteri(dummy, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTextureParameteri(dummy, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTextureParameteri(dummy, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
            glTextureParameteri(dummy, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
            const float one = 1.0f;
            glTextureSubImage2D(dummy, 0, 0, 0, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &one);
        }
        tex = dummy;
    }
    glBindTextureUnit(kShadowTextureUnit, tex);
}

void setShadowUniforms(Shader& sh, const ShadowUniforms& u, bool passDepthOnly) {
    sh.set("uShadowPass", passDepthOnly ? 1.0f : 0.0f);
    sh.set("uShadowOn", u.on && !passDepthOnly ? 1.0f : 0.0f);
    sh.set("uShadowViewProj", u.viewProj);
    sh.set("uShadowTexel", u.texelWorld);
    sh.set("uShadowNormalOffset", u.normalOffset);
    sh.set("uShadowBias", u.biasDepth);
    sh.set("uShadowPcf", u.pcf);
}

}  // namespace gfx
