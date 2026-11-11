#include "core/metrics.h"

#include <cstdio>
#include <filesystem>

namespace core {

bool Metrics::open(const std::string& path) {
    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    m_out.open(path, std::ios::trunc);
    return m_out.is_open();
}

int Metrics::column(const std::string& name) {
    if (m_headerWritten) {
        std::fprintf(stderr, "[WARN] Metrics：表头已写出，忽略新列 %s\n", name.c_str());
        return -1;
    }
    m_names.push_back(name);
    m_values.push_back(0.0);
    return static_cast<int>(m_names.size()) - 1;
}

void Metrics::set(int col, double value) {
    if (col >= 0 && col < static_cast<int>(m_values.size())) m_values[col] = value;
}

void Metrics::writeRow(long long step, double t) {
    if (!m_out.is_open()) return;
    if (!m_headerWritten) {
        m_out << "step,t";
        for (const auto& n : m_names) m_out << ',' << n;
        m_out << '\n';
        m_headerWritten = true;
    }
    // %.9g：足够看出浮点差异，又不至于太长。确定性对比时同样的计算会得到同样的字符串。
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%lld,%.9g", step, t);
    m_out << buf;
    for (double v : m_values) {
        std::snprintf(buf, sizeof(buf), ",%.9g", v);
        m_out << buf;
    }
    m_out << '\n';
}

void Metrics::close() {
    if (m_out.is_open()) m_out.close();
}

}  // namespace core
