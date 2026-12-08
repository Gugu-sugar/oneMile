#include "gfx/texture.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <glad/gl.h>
#include <stb_image.h>

namespace gfx {

namespace {
// GL 4.6 / 扩展 EXT_texture_filter_anisotropic 的常量（glad 生成时没带这个扩展，这里自己写）
constexpr GLenum kMaxAnisotropy = 0x84FE;
constexpr GLenum kMaxMaxAnisotropy = 0x84FF;

// 驱动支持各向异性过滤时返回最大倍数，否则 0（只查一次）
float anisotropyLimit() {
    static float limit = -1.0f;
    if (limit >= 0.0f) return limit;
    limit = 0.0f;
    GLint n = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (GLint i = 0; i < n; ++i) {
        const char* e = reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i)));
        if (e && (std::strcmp(e, "GL_EXT_texture_filter_anisotropic") == 0 ||
                  std::strcmp(e, "GL_ARB_texture_filter_anisotropic") == 0)) {
            GLfloat m = 0.0f;
            glGetFloatv(kMaxMaxAnisotropy, &m);
            limit = m;
            break;
        }
    }
    return limit;
}
}  // namespace

Image loadImage(const std::string& path, int channels, bool flipY) {
    Image img;
    int w = 0, h = 0, n = 0;
    unsigned char* px = stbi_load(path.c_str(), &w, &h, &n, channels);
    if (!px) return img;
    img.width = w;
    img.height = h;
    img.channels = channels;
    const size_t row = static_cast<size_t>(w) * channels;
    img.data.resize(row * h);
    for (int y = 0; y < h; ++y)
        std::memcpy(&img.data[row * y], px + row * (flipY ? h - 1 - y : y), row);
    stbi_image_free(px);
    return img;
}

Texture2D::~Texture2D() { destroy(); }

bool Texture2D::setLevel(int level, const Image& img) {
    if (!m_tex || !img.valid()) return false;
    static const GLenum kFormat[5] = {0, GL_RED, GL_RG, GL_RGB, GL_RGBA};
    if (img.channels < 1 || img.channels > 4) return false;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage2D(m_tex, level, 0, 0, img.width, img.height, kFormat[img.channels], GL_UNSIGNED_BYTE, img.data.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    return true;
}

void Texture2D::destroy() {
    if (m_tex) glDeleteTextures(1, &m_tex);
    m_tex = 0;
}

bool Texture2D::create(const Image& img, bool srgb) {
    destroy();
    if (!img.valid()) return false;
    GLenum internal = GL_R8, format = GL_RED;
    switch (img.channels) {
        case 1: internal = GL_R8; format = GL_RED; break;
        case 2: internal = GL_RG8; format = GL_RG; break;
        case 3: internal = srgb ? GL_SRGB8 : GL_RGB8; format = GL_RGB; break;
        case 4: internal = srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8; format = GL_RGBA; break;
        default: return false;
    }
    // mip 级数 = log2(最长边) + 1：一直缩到 1×1
    const int levels = 1 + static_cast<int>(std::floor(std::log2(static_cast<float>(std::max(img.width, img.height)))));
    glCreateTextures(GL_TEXTURE_2D, 1, &m_tex);
    glTextureStorage2D(m_tex, levels, internal, img.width, img.height);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);  // 1、3 通道的行不一定是 4 字节对齐
    glTextureSubImage2D(m_tex, 0, 0, 0, img.width, img.height, format, GL_UNSIGNED_BYTE, img.data.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glGenerateTextureMipmap(m_tex);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTextureParameteri(m_tex, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTextureParameteri(m_tex, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);  // 三线性
    glTextureParameteri(m_tex, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    const float aniso = anisotropyLimit();
    if (aniso > 1.0f) glTextureParameterf(m_tex, kMaxAnisotropy, std::min(8.0f, aniso));
    return true;
}

void Texture2D::bind(int unit) const { glBindTextureUnit(static_cast<GLuint>(unit), m_tex); }

}  // namespace gfx
