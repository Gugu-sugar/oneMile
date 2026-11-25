#include "core/input.h"

#include <GLFW/glfw3.h>
#include <imgui.h>

namespace core {
namespace {

struct KeyInfo {
    Key key;
    int glfwKey;
    const char* name;
};

constexpr KeyInfo kKeys[] = {
    {Key::Throttle, GLFW_KEY_W, "W"},       {Key::Brake, GLFW_KEY_S, "S"},
    {Key::HardBrake, GLFW_KEY_SPACE, "SPACE"}, {Key::Left, GLFW_KEY_A, "A"},
    {Key::Right, GLFW_KEY_D, "D"},          {Key::LookBox, GLFW_KEY_TAB, "TAB"},
    {Key::Restart, GLFW_KEY_R, "R"},        {Key::Pause, GLFW_KEY_ESCAPE, "ESC"},
    {Key::NextOrder, GLFW_KEY_ENTER, "ENTER"},  // T013
};
static_assert(sizeof(kKeys) / sizeof(kKeys[0]) == static_cast<size_t>(Key::Count));

}  // namespace

KeyBits pollKeyboard(GLFWwindow* window) {
    if (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureKeyboard) return 0;
    KeyBits bits = 0;
    for (const auto& k : kKeys)
        if (glfwGetKey(window, k.glfwKey) == GLFW_PRESS) bits |= keyBit(k.key);
    return bits;
}

const char* keyName(Key k) { return kKeys[static_cast<size_t>(k)].name; }

bool keyFromName(std::string_view name, Key& out) {
    for (const auto& k : kKeys)
        if (name == k.name) {
            out = k.key;
            return true;
        }
    return false;
}

std::string formatKeys(KeyBits bits) {
    std::string s;
    for (const auto& k : kKeys)
        if (bits & keyBit(k.key)) {
            if (!s.empty()) s += ' ';
            s += k.name;
        }
    return s.empty() ? "-" : s;
}

}  // namespace core
