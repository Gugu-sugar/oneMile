#pragma once
#include <array>
#include <filesystem>
#include <map>
#include <string>

namespace core {

// 可调参数表，对应 config/tuning.json。所有「手感数值」都放这里，不写死在代码里。
//
// 文件格式（两级：组 → 参数）：
//   { "sandbox": { "accel": { "value": 3.0, "min": 0, "max": 10, "desc": "油门加速度 m/s²" } },
//     "sky":     { "zenith": { "value": [0.2,0.4,0.8], "desc": "天顶颜色" , "_owner": "human" } } }
//
// 规则：
//  · 代码用 def() 登记参数。值以文件为准；min/max/desc 以代码为准；文件里没有就补上默认值。
//  · 人在 F1 面板里改过并保存的项会写上 "_owner": "human"，模型不得擅自改动（CLAUDE.md）。
//  · 模拟代码每步通过 f() 读值。同一个文件 = 同一组值 = 回放可复现；hash() 写进回放文件头用来核对。
class Tuning {
public:
    enum class Type { Float, Color };
    struct Entry {
        Type type = Type::Float;
        std::array<double, 3> value{};  // Float 只用 [0]
        std::array<double, 3> savedValue{};  // 最近一次加载或成功保存的值，供分组撤销
        double min = 0, max = 1;
        std::string desc;
        bool humanOwned = false;  // 文件里的 "_owner": "human"
        bool editedInPanel = false;  // 本次运行在面板里改过、还没保存
    };

    static Tuning& instance();

    // 绑定文件并加载。文件不存在不算错（会在第一次 save 时创建）。
    bool open(const std::string& path);
    // 从 JSON 文本加载（单元测试用）。失败时保留旧值。
    bool loadFromString(const std::string& text, std::string& err);
    std::string toJsonString() const;

    double def(const std::string& key, double defaultValue, double min, double max, const std::string& desc);
    std::array<double, 3> defColor(const std::string& key, std::array<double, 3> defaultValue, const std::string& desc);
    double f(const std::string& key) const;
    std::array<double, 3> color(const std::string& key) const;

    // 命令行 --set（Q40、D063）：本次运行临时覆盖。f() 和 def() 优先返回覆盖值；
    // 覆盖值不进 entries，所以 save() 不会把它写回文件，热重载也不会冲掉它。
    void setOverride(const std::string& key, double value) { m_overrides[key] = value; }
    const std::map<std::string, double>& overrides() const { return m_overrides; }

    // 面板用：直接改值并标记为「面板改过」
    std::map<std::string, Entry>& entries() { return m_entries; }
    void markEdited(const std::string& key);
    void revertEdit(const std::string& key);
    bool dirty() const { return m_dirty; }

    // 文件被外部修改时重新加载；返回是否重载了
    bool pollReload(double nowSeconds);  // 内部按 0.5 秒节流
    bool reload();
    // 写回文件；把面板改过的项标记为 human
    bool save();
    // 有新登记的参数（文件里原来没有）时保存一次
    void saveIfNewEntries();

    // 所有参数取值的哈希（FNV-1a，十六进制字符串）
    std::string hash() const;
    const std::string& path() const { return m_path; }

    void clear();  // 单元测试用

private:
    Entry* find(const std::string& key);
    void applyJson(const void* json);  // nlohmann::json*，避免在头文件里引入 json

    std::map<std::string, Entry> m_entries;  // 键为 "组.名"；std::map 保证遍历和保存时顺序稳定
    std::map<std::string, double> m_overrides;  // --set 的临时覆盖
    std::string m_path;
    std::filesystem::file_time_type m_mtime{};
    bool m_dirty = false;
    bool m_hasNewEntries = false;
};

}  // namespace core
