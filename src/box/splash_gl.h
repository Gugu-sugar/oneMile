#pragma once
#include <vector>

#include <glm/glm.hpp>

#include "box/splash.h"
#include "gfx/shader.h"

namespace box {

// 飞溅液团、液滴的绘制（T022）：每颗一个朝向相机的小方片，一次实例化 draw call 画完。
//
// 方片的 4 个顶点不需要网格：顶点着色器里由 gl_VertexID（0..3）算出四个角。
// 每个实例（一颗）传三个 vec4：位置 + 半径、速度、形状（种子、年龄、是不是液团）。顶点着色器把方片沿屏幕上的速度方向拉长，
// 片元着色器先抠出轮廓（液滴是圆，液团是边缘起伏、会晃的不规则团，D085），再把里面的点当成鼓起来的曲面算法线
// （「冒名顶替者」impostor），再走 PBR。
//
// 需要 GL 上下文：第一次 upload() 时才创建资源（单元测试里没有 GL）。
class SplashGL {
public:
    SplashGL() = default;
    ~SplashGL();
    SplashGL(const SplashGL&) = delete;
    SplashGL& operator=(const SplashGL&) = delete;

    // 把活着的液滴传进实例缓冲。alpha：渲染插值（在上一个物理步和这一步之间）。
    // radiusScale：画出来的半径 = 体积等效球的半径 × 它。返回要画的颗数（资源没建好时返回 0）
    // D086：液膜上连进三角形的点画成网格（uploadSheet），没连上的（撕下来的碎块）和小液滴一样画成公告板。
    // 先调 uploadSheet 再调 upload。
    int upload(const Splash& splash, double alpha, float radiusScale);
    int uploadSheet(const Splash& splash, const SplashParams& p, double alpha);  // 返回三角形数
    gfx::Shader& sheetShader() { return m_sheetShader; }
    void drawSheet() const;  // 调用前 sheetShader() 已经 use()、设好 uniform；双面画
    gfx::Shader& shader() { return m_shader; }
    void draw() const;  // 调用前 shader() 已经 use()、设好 uniform

private:
    struct Instance {
        glm::vec4 posRadius;  // 位置（箱子坐标系）+ 半径 m
        glm::vec4 vel;        // 速度 m/s（w 不用）
        glm::vec4 shape;      // x = 形状种子 0..1，y = 年龄 s，z = 1 液团 / 0 液滴，w 不用
    };
    bool ensure();

    gfx::Shader m_shader;
    unsigned m_vao = 0, m_vbo = 0;
    size_t m_capacity = 0;
    int m_count = 0;
    bool m_tried = false;
    std::vector<Instance> m_data;
    // 液膜网格
    struct SheetVertex {
        glm::vec3 pos, normal;
    };
    gfx::Shader m_sheetShader;
    unsigned m_sheetVao = 0, m_sheetVbo = 0, m_sheetEbo = 0;
    size_t m_sheetVCap = 0, m_sheetICap = 0;
    int m_sheetIndices = 0;
    std::vector<SheetVertex> m_sheetV;
    std::vector<unsigned> m_sheetI;
    std::vector<int> m_tris, m_remap;
    std::vector<char> m_inSheet;  // 这一帧哪些粒子已经画进网格（upload 跳过它们）
};

}  // namespace box
