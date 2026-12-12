#include "core/tuning.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

namespace core {
namespace {

using json = nlohmann::ordered_json;

std::filesystem::file_time_type mtimeOf(const std::string& path) {
    std::error_code ec;
    auto t = std::filesystem::last_write_time(path, ec);
    return ec ? std::filesystem::file_time_type{} : t;
}

bool splitKey(const std::string& key, std::string& group, std::string& name) {
    const auto dot = key.find('.');
    if (dot == std::string::npos || dot == 0 || dot + 1 == key.size()) return false;
    group = key.substr(0, dot);
    name = key.substr(dot + 1);
    return true;
}

}  // namespace

Tuning& Tuning::instance() {
    static Tuning t;
    return t;
}

void Tuning::clear() {
    m_entries.clear();
    m_overrides.clear();
    m_path.clear();
    m_mtime = {};
    m_dirty = m_hasNewEntries = false;
}

Tuning::Entry* Tuning::find(const std::string& key) {
    auto it = m_entries.find(key);
    return it == m_entries.end() ? nullptr : &it->second;
}

void Tuning::applyJson(const void* p) {
    const json& j = *static_cast<const json*>(p);
    for (const auto& [group, items] : j.items()) {
        if (!items.is_object()) continue;
        for (const auto& [name, e] : items.items()) {
            if (!e.is_object() || !e.contains("value")) continue;
            const std::string key = group + "." + name;
            Entry* existing = find(key);
            Entry fresh;
            Entry& dst = existing ? *existing : fresh;
            const json& v = e["value"];
            if (v.is_array() && v.size() == 3) {
                dst.type = Type::Color;
                for (size_t i = 0; i < 3; ++i) dst.value[i] = v[i].get<double>();
            } else if (v.is_number()) {
                if (existing && existing->type != Type::Float) continue;  // 类型对不上，忽略文件里的值
                dst.value[0] = v.get<double>();
            } else {
                continue;
            }
            dst.humanOwned = e.value("_owner", "") == "human";
            dst.savedValue = dst.value;
            dst.editedInPanel = false;
            if (!existing) {  // 代码还没 def 过：元数据先用文件里的
                dst.min = e.value("min", 0.0);
                dst.max = e.value("max", 1.0);
                dst.desc = e.value("desc", "");
                m_entries.emplace(key, dst);
            }
        }
    }
}

bool Tuning::loadFromString(const std::string& text, std::string& err) {
    json j;
    try {
        j = json::parse(text);
    } catch (const std::exception& e) {
        err = e.what();
        return false;  // 保留旧值
    }
    if (!j.is_object()) {
        err = "顶层必须是对象";
        return false;
    }
    applyJson(&j);
    m_dirty = false;
    return true;
}

std::string Tuning::toJsonString() const {
    json j = json::object();
    for (const auto& [key, e] : m_entries) {
        std::string group, name;
        if (!splitKey(key, group, name)) continue;
        json item;
        if (e.type == Type::Color) item["value"] = {e.value[0], e.value[1], e.value[2]};
        else {
            item["value"] = e.value[0];
            item["min"] = e.min;
            item["max"] = e.max;
        }
        item["desc"] = e.desc;
        if (e.humanOwned || e.editedInPanel) item["_owner"] = "human";
        j[group][name] = item;
    }
    return j.dump(2, ' ', false) + "\n";
}

bool Tuning::open(const std::string& path) {
    m_path = path;
    return reload();
}

bool Tuning::reload() {
    if (m_path.empty()) return false;
    m_mtime = mtimeOf(m_path);
    std::ifstream f(m_path, std::ios::binary);
    if (!f) {
        std::fprintf(stderr, "[INFO] tuning 文件 %s 不存在，将用默认值创建\n", m_path.c_str());
        return true;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    std::string err;
    if (!loadFromString(ss.str(), err)) {
        std::fprintf(stderr, "[TUNING ERROR] %s 解析失败，继续使用旧值：%s\n", m_path.c_str(), err.c_str());
        return false;
    }
    return true;
}

bool Tuning::pollReload(double now) {
    static double last = -1.0;
    if (m_path.empty() || (last >= 0.0 && now - last < 0.5)) return false;
    last = now;
    if (mtimeOf(m_path) == m_mtime) return false;
    if (m_dirty) std::fprintf(stderr, "[WARN] tuning 文件被外部修改，面板里未保存的改动被覆盖\n");
    const bool ok = reload();
    if (ok) std::fprintf(stderr, "[INFO] tuning 已重载：%s（哈希 %s）\n", m_path.c_str(), hash().c_str());
    return ok;
}

double Tuning::def(const std::string& key, double defaultValue, double min, double max, const std::string& desc) {
    Entry* e = find(key);
    if (!e) {
        Entry n;
        n.savedValue[0] = n.value[0] = defaultValue;
        e = &m_entries.emplace(key, n).first->second;
        m_hasNewEntries = true;
    }
    e->type = Type::Float;
    e->min = min;
    e->max = max;
    e->desc = desc;
    if (auto o = m_overrides.find(key); o != m_overrides.end()) return o->second;
    return e->value[0];
}

std::array<double, 3> Tuning::defColor(const std::string& key, std::array<double, 3> defaultValue,
                                       const std::string& desc) {
    Entry* e = find(key);
    if (!e || e->type != Type::Color) {
        Entry n;
        n.type = Type::Color;
        n.savedValue = n.value = defaultValue;
        m_entries[key] = n;
        e = find(key);
        m_hasNewEntries = true;
    }
    e->min = 0;
    e->max = 1;
    e->desc = desc;
    return e->value;
}

double Tuning::f(const std::string& key) const {
    if (!m_overrides.empty())
        if (auto o = m_overrides.find(key); o != m_overrides.end()) return o->second;
    auto it = m_entries.find(key);
    if (it == m_entries.end()) {
        std::fprintf(stderr, "[WARN] tuning 缺少参数 %s（忘了 def？）\n", key.c_str());
        return 0.0;
    }
    return it->second.value[0];
}

std::array<double, 3> Tuning::color(const std::string& key) const {
    auto it = m_entries.find(key);
    return it == m_entries.end() ? std::array<double, 3>{1, 0, 1} : it->second.value;  // 品红色：一眼看出缺参数
}

void Tuning::markEdited(const std::string& key) {
    if (Entry* e = find(key)) {
        e->editedInPanel = true;
        m_dirty = true;
    }
}

void Tuning::revertEdit(const std::string& key) {
    Entry* e = find(key);
    if (!e || !e->editedInPanel) return;
    e->value = e->savedValue;
    e->editedInPanel = false;
    m_dirty = std::any_of(m_entries.begin(), m_entries.end(), [](const auto& it) { return it.second.editedInPanel; });
}

bool Tuning::save() {
    if (!m_path.empty()) {
        std::filesystem::path p(m_path);
        if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
        std::ofstream f(m_path, std::ios::binary | std::ios::trunc);
        if (f) f << toJsonString();
        f.close();
        if (!f) {
            std::fprintf(stderr, "[TUNING ERROR] 无法写入 %s\n", m_path.c_str());
            return false;
        }
        m_mtime = mtimeOf(m_path);
        std::fprintf(stderr, "[INFO] tuning 已保存：%s\n", m_path.c_str());
    }
    // 写入成功后才移动撤销基准。未绑定文件的单测只更新内存状态。
    for (auto& [k, e] : m_entries)
        if (e.editedInPanel) {
            e.savedValue = e.value;
            e.humanOwned = true;
            e.editedInPanel = false;
        }
    m_dirty = false;
    m_hasNewEntries = false;
    return true;
}

void Tuning::saveIfNewEntries() {
    if (m_hasNewEntries && !m_path.empty()) save();
}

std::string Tuning::hash() const {
    // FNV-1a 64 位：把每个参数的「键=值」依次喂进去。std::map 保证顺序固定。
    uint64_t h = 1469598103934665603ull;
    auto feed = [&](const std::string& s) {
        for (unsigned char c : s) {
            h ^= c;
            h *= 1099511628211ull;
        }
    };
    char buf[96];
    for (const auto& [k, e] : m_entries) {
        std::snprintf(buf, sizeof(buf), "=%.17g,%.17g,%.17g;", e.value[0], e.value[1], e.value[2]);
        feed(k);
        feed(buf);
    }
    // 有 --set 覆盖时再喂进去：实际生效的参数变了，哈希也要变；没有覆盖时哈希和以前完全一样
    for (const auto& [k, v] : m_overrides) {
        std::snprintf(buf, sizeof(buf), "=%.17g;", v);
        feed("!set:" + k);
        feed(buf);
    }
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return buf;
}

}  // namespace core
