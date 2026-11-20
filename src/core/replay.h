#pragma once
#include <fstream>
#include <iosfwd>
#include <string>
#include <utility>
#include <vector>

#include "core/input.h"
#include "core/rng.h"

namespace core {

// 回放文件格式（文本，人可读、可手写）：
//
//   # 注释行以 # 开头
//   {"format":"delivery-replay","version":1,"scene":"sandbox","tuningHash":""}
//   0 W            ← 从第 0 步起按住 W
//   240 S SPACE    ← 从第 240 步起改为按住 S 和空格（W 松开）
//   480 -          ← 从第 480 步起什么都不按
//   1200 END       ← 共 1200 步，回放到这里结束
//
// 每行表示「从这一步起，按住的键变成这些」，只记录变化，所以文件很小。
// 步号必须单调不减。pressed（刚按下）不存，回放时由 InputTracker 从 down 的变化推出，
// 和实时操作的推导方式完全相同，这样录制和回放才一致。
//
// 文件头的 "seed"（T010 起，可选）：场景 PRNG 的种子，城市布局由它决定。
// 旧回放没有这个字段，按 kDefaultSeed 处理，所以版本号不变，已有回放照常可用。
struct ReplayHeader {
    int version = 1;
    std::string scene;
    std::string tuningHash;  // T002b 起填写；回放时不一致会给出警告
    std::uint64_t seed = kDefaultSeed;
};

void writeReplayHeader(std::ostream& os, const ReplayHeader& h);
void writeReplayEvent(std::ostream& os, long long step, KeyBits down);
void writeReplayEnd(std::ostream& os, long long step);

class ReplayReader {
public:
    bool load(std::istream& is, std::string& err);
    bool loadFile(const std::string& path, std::string& err);

    // 第 step 步按住的键
    KeyBits downAt(long long step) const;
    // 结束步号；文件没有 END 行时为 -1（按最后一个事件后一直保持）
    long long endStep() const { return m_end; }
    const ReplayHeader& header() const { return m_header; }
    size_t eventCount() const { return m_events.size(); }

private:
    ReplayHeader m_header;
    std::vector<std::pair<long long, KeyBits>> m_events;
    long long m_end = -1;
};

// 录制器：只在按键状态变化时写一行
class ReplayRecorder {
public:
    bool open(const std::string& path, const ReplayHeader& h);
    void record(long long step, KeyBits down);
    void close(long long endStep);
    bool isOpen() const { return m_out.is_open(); }

private:
    std::ofstream m_out;
    bool m_first = true;
    KeyBits m_last = 0;
};

}  // namespace core
