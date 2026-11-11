#pragma once
#include <string>

namespace core {

// 读回当前绑定的读帧缓冲（默认帧缓冲时读后缓冲）并存成 PNG。
// OpenGL 的原点在左下、PNG 在左上，所以写文件时上下翻转。
bool saveScreenshotPng(const std::string& path, int width, int height);

// 粗略判断截图是否「读到了东西」：像素不是全部相同。hidden 模式自检用。
bool lastScreenshotHadContent();

}  // namespace core
