#pragma once
#include <algorithm>

namespace gfx {

// T018：按距离选细节层次（LOD，Level of Detail）的档位，带迟滞。
//
// edges[0..n-1] 是从近到远的门槛（m），档位 0 = 最精细，档位 n = 比最后一道门槛还远（通常不画）。
// 没有迟滞时，档位 = 「距离 ≥ 几道门槛」。物体正好停在门槛附近时，距离的一点点抖动（相机晃、插值）
// 就会让它每帧在两档之间来回换，画面上一闪一闪。迟滞的做法：每个物体记住上一帧的档位 prev，
//   · 往远处换（prev → prev+1）要求距离 > 门槛 × (1 + hyst)；
//   · 往近处换（prev → prev−1）要求距离 < 门槛 × (1 − hyst)；
//   · 落在 [门槛 × (1 − hyst), 门槛 × (1 + hyst)] 这条「死区」里时保持原档。
// 一帧里距离变化很大（比如刚出现、相机瞬移）时可以连跳几档。prev < 0 表示新出现的物体，直接按距离选。
// 纯函数，单元测试见 tests/unit/test_lod.cpp。
inline int pickLod(int prev, float dist, const float* edges, int n, float hyst) {
    if (prev < 0 || prev > n) {
        int lvl = 0;
        while (lvl < n && dist >= edges[lvl]) ++lvl;
        return lvl;
    }
    int lvl = prev;
    while (lvl < n && dist > edges[lvl] * (1.0f + hyst)) ++lvl;      // 往远处
    while (lvl > 0 && dist < edges[lvl - 1] * (1.0f - hyst)) --lvl;  // 往近处
    return std::clamp(lvl, 0, n);
}

}  // namespace gfx
