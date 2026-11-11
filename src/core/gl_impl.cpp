// glad2 是 header-only 的：整个程序里只有这一个翻译单元定义实现。
#define GLAD_GL_IMPLEMENTATION
#include <glad/gl.h>

// stb 的实现也集中放在这里
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>
