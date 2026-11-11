#include "core/screenshot.h"

#include <glad/gl.h>
#include <stb_image_write.h>

#include <cstring>
#include <filesystem>
#include <vector>

namespace core {
namespace {
bool g_lastHadContent = false;
}

bool saveScreenshotPng(const std::string& path, int w, int h) {
    if (w <= 0 || h <= 0) return false;
    std::vector<unsigned char> px(static_cast<size_t>(w) * h * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    GLint readFbo = 0;
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readFbo);
    if (readFbo == 0) glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());

    g_lastHadContent = false;
    for (size_t i = 4; i < px.size(); i += 4)
        if (std::memcmp(&px[i], &px[0], 3) != 0) {
            g_lastHadContent = true;
            break;
        }

    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    stbi_flip_vertically_on_write(1);
    return stbi_write_png(path.c_str(), w, h, 4, px.data(), w * 4) != 0;
}

bool lastScreenshotHadContent() { return g_lastHadContent; }

}  // namespace core
