#pragma once
#include "gfx/texture.h"

namespace game::street {
// 同一张线性数据图，RG 为法线的世界 X/Z 分量，B 为亮度变化，A 为粗糙度。
constexpr float kAggregateMeters = 1.28f;
constexpr int kAggregateSize = 512;
gfx::Image aggregate(uint64_t seed, int size = kAggregateSize);
} // namespace game::street
