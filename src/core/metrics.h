#pragma once
#include <fstream>
#include <string>
#include <vector>

namespace core {

// 每个物理步写一行 CSV，给模型做数值自测用（比如「急刹后汤量下降多少」）。
// 用法：场景初始化时 column() 登记列名 → 每步 set() → 框架调用 writeRow()。
// 第一行写出后就不能再加列。没有 --log 时所有调用都是空操作。
class Metrics {
public:
    bool open(const std::string& path);
    bool enabled() const { return m_out.is_open(); }

    // 登记一列，返回列号；表头已写出后再登记会返回 -1 并警告
    int column(const std::string& name);
    void set(int col, double value);
    void writeRow(long long step, double t);
    void close();
    // 当前一行的值（单元测试用来逐位比较）
    const std::vector<double>& values() const { return m_values; }

private:
    std::ofstream m_out;
    std::vector<std::string> m_names;
    std::vector<double> m_values;
    bool m_headerWritten = false;
};

}  // namespace core
