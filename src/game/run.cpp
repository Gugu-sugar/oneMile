#include "game/run.h"

#include <algorithm>

namespace game {

int orderItems(int order) {
    switch (order) {
        case 1: return kFoodFries | kFoodCola;
        case 2: return kFoodSoup | kFoodDumpling;
        case 3: return kFoodTub;
        default: return 0;
    }
}

int itemsLeftAt(int order) {
    int left = kFoodAll;
    for (int k = 1; k < order; ++k) left &= ~orderItems(k);
    return left;
}

double orderIntegrity(int items, const FoodFractions& f) {
    double sum = 0.0;
    int n = 0;
    const auto add = [&](int bit, double v) {
        if (items & bit) {
            sum += std::clamp(v, 0.0, 1.0);
            ++n;
        }
    };
    add(kFoodFries, f.fries);
    add(kFoodSoup, f.soup);
    add(kFoodCola, f.cola);
    add(kFoodDumpling, f.dumpling);
    add(kFoodTub, f.tub);
    return n > 0 ? sum / n : 1.0;
}

void Run::start() {
    m_order = 1;
    m_phase = Phase::Ordering;
    m_records = {};
    ++m_runs;
}

void Run::record(const OrderRecord& r) {
    OrderRecord& slot = m_records[static_cast<size_t>(m_order - 1)];
    slot = r;
    slot.done = true;
    if (m_order == kOrders) m_phase = Phase::Finished;
}

void Run::restartOrder() {
    m_records[static_cast<size_t>(m_order - 1)] = OrderRecord{};
    m_phase = Phase::Ordering;
}

bool Run::advance() {
    if (m_phase != Phase::Ordering || m_order >= kOrders) return false;
    if (!m_records[static_cast<size_t>(m_order - 1)].done) return false;
    ++m_order;
    return true;
}

}  // namespace game
