#include <memory>

#include "core/scene.h"
#include "game/scenes/sandbox.h"

namespace core {

void registerAllScenes() {
    registerScene("sandbox", [] { return std::make_unique<game::SandboxScene>(); });
    // T003 起：ride_flat、box_test ……
}

}  // namespace core
