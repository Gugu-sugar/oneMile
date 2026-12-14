#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core/input.h"
#include "core/rng.h"

namespace ui { struct Layout; }

namespace core {

class Metrics;

struct RenderContext {
    int width = 0;   // 帧缓冲宽（像素）
    int height = 0;  // 帧缓冲高（像素）
};

// 场景接口。框架负责时间、输入、录制回放和日志；场景只管「更新世界」和「画出来」。
//
//   fixedUpdate：每个物理步调用一次，dt 恒为 kPhysicsDt。只能读 input，不能读键盘、时钟或随机数，
//                否则回放就不可复现。
//   render：每个渲染帧调用一次。alpha ∈ [0,1]，在上一步和当前步的状态之间插值。
class Scene {
public:
    virtual ~Scene() = default;
    virtual void registerMetrics(Metrics&) {}
    virtual void fixedUpdate(const InputState& input, double dt) = 0;
    virtual void writeMetrics(Metrics&) const {}
    virtual void render(const RenderContext& ctx, double alpha) = 0;
    virtual void debugUI() {}
    // 界面按钮产生的单步按键。只有实玩时在录制前消费，回放只读文件。
    virtual KeyBits takeUiKeys() { return 0; }
    // 只读这一帧实际画出的骑行三窗，供调参面板标注和拖动分隔线。
    virtual const ui::Layout* rideLayout() const { return nullptr; }
};

// 创建场景时框架传进来的配置（T010）。种子来自 --seed 或回放文件头的 seed 字段，
// 需要随机的场景（城市生成）用它初始化自己的 PRNG；不需要的场景忽略它。
struct SceneConfig {
    std::uint64_t seed = kDefaultSeed;
};

using SceneFactory = std::function<std::unique_ptr<Scene>(const SceneConfig&)>;

void registerScene(const std::string& name, SceneFactory factory);
std::unique_ptr<Scene> createScene(const std::string& name, const SceneConfig& cfg = {});
std::vector<std::string> sceneNames();

// 把所有场景注册进来（在 src/game/scenes/register.cpp 里实现）。
// 显式调用而不是靠静态初始化自动注册：静态库里没被引用的 .obj 会被链接器丢掉。
void registerAllScenes();

}  // namespace core
