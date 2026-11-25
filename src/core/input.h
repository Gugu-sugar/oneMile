#pragma once
#include <cstdint>
#include <string>
#include <string_view>

struct GLFWwindow;

namespace core {

// 游戏用到的按键（design.md「操作方案」）。顺序即位掩码中的位号，**不要改动已有顺序**，
// 否则旧的回放文件会失效。
enum class Key : uint8_t {
    Throttle = 0,  // W
    Brake,         // S 轻刹
    HardBrake,     // 空格 急刹
    Left,          // A
    Right,         // D
    LookBox,       // Tab 回头看箱子
    Restart,       // R 重开本单
    Pause,         // Esc
    NextOrder,     // Enter 下一单（T013，追加在末尾，旧回放不受影响）
    Count
};

using KeyBits = uint16_t;
constexpr KeyBits keyBit(Key k) { return static_cast<KeyBits>(1u << static_cast<unsigned>(k)); }

// 一个物理步的输入快照。模拟代码**只读它，不直接查键盘**，这是能录制和回放的关键。
struct InputState {
    KeyBits down = 0;     // 本步按住的键
    KeyBits pressed = 0;  // 本步「刚按下」的键（上一步没按、这一步按了）

    bool isDown(Key k) const { return (down & keyBit(k)) != 0; }
    bool wasPressed(Key k) const { return (pressed & keyBit(k)) != 0; }
};

// 把逐步的 down 序列变成 InputState，并推导出 pressed。
// 一帧里走两步时，只有第一步的 pressed 为真（第二步的 down 和上一步相同），所以 R 不会被触发两次。
class InputTracker {
public:
    InputState next(KeyBits down) {
        InputState s{down, static_cast<KeyBits>(down & ~m_prev)};
        m_prev = down;
        return s;
    }
    void reset() { m_prev = 0; }

private:
    KeyBits m_prev = 0;
};

// 读取当前键盘状态。ImGui 正在占用键盘（比如在输入框里打字）时返回 0。
KeyBits pollKeyboard(GLFWwindow* window);

// 按键名（用于回放文件）：W S SPACE A D TAB R ESC ENTER
const char* keyName(Key k);
bool keyFromName(std::string_view name, Key& out);
// "W SPACE" 这样的字符串；没有按键时为 "-"
std::string formatKeys(KeyBits bits);

}  // namespace core
