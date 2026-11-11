#include "core/scene.h"

#include <map>

namespace core {
namespace {
std::map<std::string, SceneFactory>& registry() {
    static std::map<std::string, SceneFactory> r;
    return r;
}
}  // namespace

void registerScene(const std::string& name, SceneFactory factory) { registry()[name] = std::move(factory); }

std::unique_ptr<Scene> createScene(const std::string& name) {
    auto it = registry().find(name);
    return it == registry().end() ? nullptr : it->second();
}

std::vector<std::string> sceneNames() {
    std::vector<std::string> names;
    for (const auto& [n, f] : registry()) names.push_back(n);
    return names;
}

}  // namespace core
