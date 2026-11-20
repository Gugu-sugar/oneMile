#include "gfx/frustum.h"

#include <cmath>

namespace gfx {

void Frustum::extract(const glm::mat4& m) {
    // glm 是列主序：m[col][row]。第 i 行 = (m[0][i], m[1][i], m[2][i], m[3][i])
    auto row = [&](int i) { return glm::vec4(m[0][i], m[1][i], m[2][i], m[3][i]); };
    const glm::vec4 r0 = row(0), r1 = row(1), r2 = row(2), r3 = row(3);
    const glm::vec4 raw[6] = {r3 + r0, r3 - r0, r3 + r1, r3 - r1, r3 + r2, r3 - r2};
    for (int i = 0; i < 6; ++i) {
        const glm::vec3 n(raw[i]);
        const float len = glm::length(n);
        m_planes[i].n = n / len;
        m_planes[i].d = raw[i].w / len;
    }
}

bool Frustum::sphereVisible(const glm::vec3& c, float r) const {
    for (const Plane& p : m_planes)
        if (p.distance(c) < -r) return false;
    return true;
}

}  // namespace gfx
