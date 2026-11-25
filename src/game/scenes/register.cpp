#include <memory>

#include "core/scene.h"
#include "game/scenes/box_test.h"
#include "game/scenes/city.h"
#include "game/scenes/delivery.h"
#include "game/scenes/playtest.h"
#include "game/scenes/ride_flat.h"
#include "game/scenes/road_test.h"
#include "game/scenes/sandbox.h"

namespace core {

void registerAllScenes() {
    // 只有 city 和 delivery 用种子（T010、T013），其余场景没有随机内容，忽略 SceneConfig
    registerScene("sandbox", [](const SceneConfig&) { return std::make_unique<game::SandboxScene>(); });
    registerScene("ride_flat", [](const SceneConfig&) { return std::make_unique<game::RideFlatScene>(); });
    registerScene("box_test", [](const SceneConfig&) { return std::make_unique<game::BoxTestScene>(); });
    registerScene("playtest", [](const SceneConfig&) { return std::make_unique<game::PlaytestScene>(); });
    registerScene("city", [](const SceneConfig& c) { return std::make_unique<game::CityScene>(c.seed); });
    registerScene("road_test", [](const SceneConfig&) { return std::make_unique<game::RoadTestScene>(); });  // T012
    registerScene("delivery", [](const SceneConfig& c) { return std::make_unique<game::DeliveryScene>(c.seed); });  // T013
}

}  // namespace core
