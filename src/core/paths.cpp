#include "core/paths.h"

namespace core {
namespace {
std::string& rootRef() {
    static std::string r = PROJECT_ROOT;
    return r;
}
}  // namespace

void setProjectRoot(const std::string& root) { rootRef() = root; }
const std::string& projectRoot() { return rootRef(); }
std::string projectPath(const std::string& relative) { return rootRef() + "/" + relative; }

}  // namespace core
