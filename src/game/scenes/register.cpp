#include <memory>

#include "core/scene.h"
#include "game/scenes/box_test.h"
#include "game/scenes/playtest.h"
#include "game/scenes/ride_flat.h"
#include "game/scenes/sandbox.h"

namespace core {

void registerAllScenes() {
    registerScene("sandbox", [] { return std::make_unique<game::SandboxScene>(); });
    registerScene("ride_flat", [] { return std::make_unique<game::RideFlatScene>(); });
    registerScene("box_test", [] { return std::make_unique<game::BoxTestScene>(); });
    registerScene("playtest", [] { return std::make_unique<game::PlaytestScene>(); });
}

}  // namespace core
