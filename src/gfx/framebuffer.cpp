#include "gfx/framebuffer.h"

#include <glad/gl.h>

#include <cstdio>

namespace gfx {

Framebuffer::~Framebuffer() { destroy(); }

void Framebuffer::destroy() {
    if (m_fbo) glDeleteFramebuffers(1, &m_fbo);
    if (m_color) glDeleteTextures(1, &m_color);
    if (m_depth) glDeleteRenderbuffers(1, &m_depth);
    m_fbo = m_color = m_depth = 0;
    m_w = m_h = 0;
}

bool Framebuffer::ensureSize(int w, int h) {
    if (w <= 0 || h <= 0) return false;
    if (m_fbo && w == m_w && h == m_h) return true;
    destroy();
    // DSA 写法（GL 4.5）：直接对对象操作，不需要先 bind
    glCreateTextures(GL_TEXTURE_2D, 1, &m_color);
    glTextureStorage2D(m_color, 1, m_format == Format::Rgba16f ? GL_RGBA16F : GL_RGBA8, w, h);
    glTextureParameteri(m_color, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(m_color, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(m_color, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(m_color, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    // 深度只用来做 Z-buffer，不需要采样，所以用渲染缓冲（renderbuffer）而不是纹理
    glCreateRenderbuffers(1, &m_depth);
    glNamedRenderbufferStorage(m_depth, GL_DEPTH_COMPONENT24, w, h);

    glCreateFramebuffers(1, &m_fbo);
    glNamedFramebufferTexture(m_fbo, GL_COLOR_ATTACHMENT0, m_color, 0);
    glNamedFramebufferRenderbuffer(m_fbo, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, m_depth);
    const GLenum status = glCheckNamedFramebufferStatus(m_fbo, GL_FRAMEBUFFER);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        std::fprintf(stderr, "[WARN] FBO 不完整：0x%X（%d×%d）\n", status, w, h);
        destroy();
        return false;
    }
    m_w = w;
    m_h = h;
    return true;
}

void Framebuffer::bind() const {
    glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    glViewport(0, 0, m_w, m_h);
}

void Framebuffer::bindDefault() { glBindFramebuffer(GL_FRAMEBUFFER, 0); }

void Framebuffer::blitToDefault(int x, int y, int w, int h) const {
    if (!m_fbo || w <= 0 || h <= 0) return;
    glBlitNamedFramebuffer(m_fbo, 0, 0, 0, m_w, m_h, x, y, x + w, y + h, GL_COLOR_BUFFER_BIT, GL_LINEAR);
}

}  // namespace gfx
