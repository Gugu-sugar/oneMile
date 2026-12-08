#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace gfx {

// 一张放在内存里的 8 位图像（T023）：行优先，从上到下、每像素 channels 个字节。
// 程序化贴图（box::materials）生成它，读文件也读成它；两种来源最后都交给 Texture2D::create。
struct Image {
    int width = 0, height = 0, channels = 0;
    std::vector<uint8_t> data;
    bool valid() const { return width > 0 && height > 0 && data.size() == static_cast<size_t>(width) * height * channels; }
};

// 读 JPG / PNG（stb_image），强制转成 channels 个通道（1 = 灰度、3 = RGB、4 = RGBA）。失败返回无效图像。
// 图片文件是从上往下存的，OpenGL 的纹理坐标 v = 0 在下面：flipY 时上下翻转，让第 0 行 = v = 0，
// 这样 OpenGL 约定的法线贴图（G 通道朝 +v）方向才对。
Image loadImage(const std::string& path, int channels, bool flipY = true);

// 二维纹理（T023）：课上的「纹理映射」——把一张图贴到表面上，片元着色器按纹理坐标去图里取颜色。
//   - 重复平铺（GL_REPEAT）：坐标超出 [0,1] 就绕回来，所以一张能无缝平铺的小图可以贴满整面墙；
//   - mipmap：预先算好 1/2、1/4……大小的缩小版。远处一个像素盖住贴图上很多个纹素，直接采样会闪烁（走样），
//     改从对应大小的缩小版里采样（三线性：两级 mip 之间再插值）；
//   - 各向异性过滤：斜着看的表面，一个像素在贴图上的覆盖范围是细长的，沿长边多采几次，斜面不糊。
// 颜色图要用 sRGB 格式（GPU 采样时自动解码成线性，D077）；法线、粗糙度这类「数据」必须用线性格式，否则数值会被扭曲。
class Texture2D {
public:
    Texture2D() = default;
    ~Texture2D();
    Texture2D(const Texture2D&) = delete;
    Texture2D& operator=(const Texture2D&) = delete;

    // srgb 只对 3、4 通道有效。需要 GL 上下文。
    bool create(const Image& img, bool srgb);
    void destroy();
    // 用自己算的图覆盖第 level 级 mip（T023：粗糙度 mip 链）。尺寸必须等于这一级的尺寸，通道数同 create。
    bool setLevel(int level, const Image& img);
    void bind(int unit) const;
    unsigned id() const { return m_tex; }
    bool valid() const { return m_tex != 0; }

private:
    unsigned m_tex = 0;
};

}  // namespace gfx
