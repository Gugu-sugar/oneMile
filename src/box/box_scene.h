#pragma once
#include <glm/glm.hpp>

#include "box/box_input.h"
#include "gfx/camera.h"
#include "gfx/framebuffer.h"
#include "gfx/mesh.h"
#include "gfx/shader.h"

namespace box {

// 箱子尺寸和碗的剖面，单位米（tuning：box.* / bowl.*）。T005 的汤会用同一套碗的剖面。
struct BoxGeometry {
    float innerWidth = 0.40f;   // 箱内宽（x）和深（z）
    float innerHeight = 0.38f;  // 箱内高（y）
    float bowlRadius = 0.08f;   // 碗口内半径 R
    float bowlDepth = 0.055f;   // 碗内深 D：碗内壁是抛物面 y = 碗底 + D·(r/R)²
    float bowlThickness = 0.006f;

    float floorY() const { return -0.5f * innerHeight; }        // 箱底（箱子坐标系，原点在箱子中心）
    float bowlBottomY() const { return floorY() + bowlThickness; }  // 碗内壁最低点
};

// 保温箱内部：接收 BoxInput，画出箱子里面的样子。
//
// 坐标系就是 BoxInput 的箱子坐标系：x 右、y 上、z 后（车头朝 -z），原点在箱子中心。
// 相机固定在这个坐标系里（从车尾上方看进箱口），所以箱子在画面里不动，动的是里面的东西；
// 这正是骑手回头看箱子的感受。
//
// 本卡（T004）只有箱壁、碗和一根「等效重力箭头」；T005 在 step() 里加汤的模拟。
class BoxScene {
public:
    BoxScene();  // 登记 box.* / bowl.* / boxview.* 参数
    ~BoxScene();

    void reset();
    // 每个物理步调用一次：记录本步的输入（T005 起在这里推进汤）
    void step(const BoxInput& in, double dt);
    const BoxInput& input() const { return m_in; }

    // 渲染到内部 FBO（w×h 像素，应与要贴的格子同尺寸），再拷到默认帧缓冲的 (x,y,w,h)
    void renderTo(int x, int y, int w, int h, double alpha);

    static BoxGeometry readGeometry();

private:
    void initGL();

    BoxInput m_in;
    glm::vec3 m_geffPrev{0.0f, -9.81f, 0.0f}, m_geffCurr{0.0f, -9.81f, 0.0f};  // 渲染插值用

    bool m_glTried = false;
    gfx::Shader m_lambert;
    gfx::Mesh m_cube, m_bowl;
    BoxGeometry m_bowlBuiltFor;  // 碗的网格按哪组参数生成的（参数变了就重建）
    gfx::Framebuffer m_fbo;
    gfx::Camera m_camera;
};

// 碗的网格（抛物面旋转体：内壁 + 外壁 + 碗沿），法线解析计算。纯 CPU，可单元测试。
void bowlMeshData(const BoxGeometry& g, int segments, int rings, std::vector<gfx::Vertex>& v,
                  std::vector<uint32_t>& idx);

}  // namespace box
