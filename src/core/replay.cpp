#include "core/replay.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

namespace core {

void writeReplayHeader(std::ostream& os, const ReplayHeader& h) {
    nlohmann::json j = {{"format", "delivery-replay"},
                        {"version", h.version},
                        {"scene", h.scene},
                        {"tuningHash", h.tuningHash},
                        {"seed", h.seed}};
    os << "# 送外卖模拟器 输入回放。每行：<步号> <按住的键…>，- 表示不按；END 表示结束\n";
    os << j.dump() << '\n';
}

void writeReplayEvent(std::ostream& os, long long step, KeyBits down) {
    os << step << ' ' << formatKeys(down) << '\n';
}

void writeReplayEnd(std::ostream& os, long long step) { os << step << " END\n"; }

bool ReplayReader::load(std::istream& is, std::string& err) {
    m_events.clear();
    m_end = -1;
    m_header = {};
    bool haveHeader = false;
    long long lastStep = -1;
    std::string line;
    int lineNo = 0;
    auto fail = [&](const std::string& msg) {
        err = "第 " + std::to_string(lineNo) + " 行：" + msg;
        return false;
    };
    while (std::getline(is, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const auto first = line.find_first_not_of(" \t");
        if (first == std::string::npos || line[first] == '#') continue;
        if (line[first] == '{') {
            if (haveHeader) return fail("重复的文件头");
            try {
                const auto j = nlohmann::json::parse(line);
                if (j.value("format", "") != "delivery-replay") return fail("不是回放文件");
                m_header.version = j.value("version", 0);
                m_header.scene = j.value("scene", "");
                m_header.tuningHash = j.value("tuningHash", "");
                // seed 可选（T010 起）：没有时用默认种子；必须是非负整数
                if (j.contains("seed")) {
                    if (!j["seed"].is_number_unsigned()) return fail("seed 必须是非负整数");
                    m_header.seed = j["seed"].get<std::uint64_t>();
                }
            } catch (const std::exception& e) {
                return fail(std::string("文件头 JSON 解析失败：") + e.what());
            }
            if (m_header.version != 1) return fail("不支持的版本");
            haveHeader = true;
            continue;
        }
        if (m_end >= 0) return fail("END 之后不能再有内容");
        std::istringstream ls(line);
        long long step = 0;
        if (!(ls >> step) || step < 0) return fail("缺少步号");
        if (step < lastStep) return fail("步号必须单调不减");
        lastStep = step;
        KeyBits bits = 0;
        bool sawToken = false;
        std::string tok;
        while (ls >> tok) {
            sawToken = true;
            if (tok == "END") {
                m_end = step;
                break;
            }
            if (tok == "-") continue;
            Key k;
            if (!keyFromName(tok, k)) return fail("未知按键 " + tok);
            bits |= keyBit(k);
        }
        if (!sawToken) return fail("步号后缺少按键（不按请写 -）");
        if (m_end < 0) {
            // 同一步写了多行时，以最后一行为准
            if (!m_events.empty() && m_events.back().first == step) m_events.back().second = bits;
            else m_events.emplace_back(step, bits);
        }
    }
    if (!haveHeader) {
        err = "缺少文件头";
        return false;
    }
    return true;
}

bool ReplayReader::loadFile(const std::string& path, std::string& err) {
    std::ifstream f(path);
    if (!f) {
        err = "打不开 " + path;
        return false;
    }
    return load(f, err);
}

KeyBits ReplayReader::downAt(long long step) const {
    // 找最后一个步号 <= step 的事件
    auto it = std::upper_bound(m_events.begin(), m_events.end(), step,
                               [](long long s, const auto& e) { return s < e.first; });
    if (it == m_events.begin()) return 0;
    return std::prev(it)->second;
}

bool ReplayRecorder::open(const std::string& path, const ReplayHeader& h) {
    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    m_out.open(path, std::ios::trunc);
    if (!m_out) return false;
    writeReplayHeader(m_out, h);
    m_first = true;
    return true;
}

void ReplayRecorder::record(long long step, KeyBits down) {
    if (!m_out.is_open()) return;
    if (m_first || down != m_last) writeReplayEvent(m_out, step, down);
    m_first = false;
    m_last = down;
}

void ReplayRecorder::close(long long endStep) {
    if (!m_out.is_open()) return;
    writeReplayEnd(m_out, endStep);
    m_out.close();
}

}  // namespace core
