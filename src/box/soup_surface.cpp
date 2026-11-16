#include "box/soup_surface.h"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace box {
namespace {
constexpr float kHideBelow = 0.002f;  // 附近完全没有汤的顶点沉到碗壁下面 2 mm，被碗壁的深度挡住
}  // namespace

void buildSoupSurface(const SoupSwe& soup, const std::vector<double>* prevDepths, double alpha, float yBase,
                      double dryDepth, std::vector<SoupVertex>& out) {
    const int n = soup.n();
    out.resize(static_cast<size_t>(n) * n);
    if (n == 0) return;
    const std::vector<double>& cur = soup.depths();
    const bool lerp = prevDepths && prevDepths->size() == cur.size();
    const double rim = soup.bowl().depth;

    // 0) 要画的水深：上一步和这一步之间插值。碗外的格子是 0
    std::vector<double> hDraw(cur.size(), 0.0);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const size_t k = static_cast<size_t>(j) * n + i;
            if (!soup.inside(i, j)) continue;
            hDraw[k] = lerp ? (*prevDepths)[k] + (cur[k] - (*prevDepths)[k]) * alpha : cur[k];
        }
    // （修订 1 在这里有一步「薄层平滑」，修订 2 删掉了：它不分干湿地做平均，会把水抹到干的碗壁上，
    //   静止的汤周围也多出一圈淡色的环，看起来像另一层液体。现在挂壁的薄水膜按「干」处理，见 dryDepth。）

    // 1) 每格的汤面高度 η 和「有没有汤」。碗外的格子把碗沿当作它的「碗底」
    std::vector<double> eta(cur.size()), bed(cur.size());
    std::vector<uint8_t> state(cur.size());  // 0 = 附近没有汤，1 = 有汤，2 = 干的但挨着汤（汤面延伸过来）
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const size_t k = static_cast<size_t>(j) * n + i;
            const double h = hDraw[k];
            bed[k] = soup.inside(i, j) ? soup.bed(i, j) : rim;
            state[k] = soup.inside(i, j) && h > dryDepth ? 1 : 0;
            eta[k] = bed[k] + (state[k] ? h : 0.0);
        }
    // 2) 干的格子：取周围 8 格里有汤的格子的平均汤面，当作延伸过来的汤面
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const size_t k = static_cast<size_t>(j) * n + i;
            if (state[k] == 1) continue;
            double sum = 0;
            int cnt = 0;
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di) {
                    const int ii = i + di, jj = j + dj;
                    if (ii < 0 || jj < 0 || ii >= n || jj >= n) continue;
                    const size_t kk = static_cast<size_t>(jj) * n + ii;
                    if (state[kk] == 1) {
                        sum += eta[kk];
                        ++cnt;
                    }
                }
            if (cnt > 0) {
                eta[k] = sum / cnt;
                state[k] = 2;
            }
        }
    // 3) 顶点。法线：汤面 y = η(x, z) 的法线 ∝ (−∂η/∂x, 1, −∂η/∂z)，偏导用相邻格的差分
    const double dx = soup.cellSize();
    auto slope = [&](size_t k, size_t kPrev, bool hasPrev, size_t kNext, bool hasNext) {
        const bool p = hasPrev && state[kPrev] != 0, q = hasNext && state[kNext] != 0;
        if (p && q) return (eta[kNext] - eta[kPrev]) / (2.0 * dx);  // 中心差分
        if (q) return (eta[kNext] - eta[k]) / dx;                   // 一边没有汤：单边差分
        if (p) return (eta[k] - eta[kPrev]) / dx;
        return 0.0;
    };
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const size_t k = static_cast<size_t>(j) * n + i;
            const glm::dvec2 c = soup.cellCenter(i, j);
            SoupVertex& v = out[k];
            if (state[k] == 0) {
                v.pos = glm::vec3(static_cast<float>(c.x), yBase + static_cast<float>(bed[k]) - kHideBelow,
                                  static_cast<float>(c.y));
                v.normal = glm::vec3(0.0f, 1.0f, 0.0f);
                v.depth = -1.0f;
                continue;
            }
            const double sx = slope(k, k - 1, i > 0, k + 1, i + 1 < n);
            const double sz = slope(k, k - static_cast<size_t>(n), j > 0, k + static_cast<size_t>(n), j + 1 < n);
            v.pos = glm::vec3(static_cast<float>(c.x), yBase + static_cast<float>(eta[k]), static_cast<float>(c.y));
            v.normal = glm::normalize(glm::vec3(static_cast<float>(-sx), 1.0f, static_cast<float>(-sz)));
            v.depth = static_cast<float>(eta[k] - bed[k]);
        }
}

void soupSurfaceIndices(int n, std::vector<uint32_t>& idx) {
    idx.clear();
    if (n < 2) return;
    idx.reserve(static_cast<size_t>(n - 1) * (n - 1) * 6);
    for (int j = 0; j + 1 < n; ++j)
        for (int i = 0; i + 1 < n; ++i) {
            const auto a = static_cast<uint32_t>(j * n + i), b = a + 1;
            const auto c = a + static_cast<uint32_t>(n), d = c + 1;
            idx.insert(idx.end(), {a, c, b, b, c, d});  // x 向右、z 朝观察者：从上方看逆时针
        }
}

SoupSurfaceGL::~SoupSurfaceGL() { destroy(); }

void SoupSurfaceGL::destroy() {
    if (m_vao) glDeleteVertexArrays(1, &m_vao);
    if (m_vbo) glDeleteBuffers(1, &m_vbo);
    if (m_ebo) glDeleteBuffers(1, &m_ebo);
    m_vao = m_vbo = m_ebo = 0;
    m_n = m_indexCount = 0;
}

void SoupSurfaceGL::upload(int n, const std::vector<SoupVertex>& vertices) {
    if (n < 2 || vertices.size() != static_cast<size_t>(n) * n) return;
    const auto bytes = static_cast<GLsizeiptr>(vertices.size() * sizeof(SoupVertex));
    if (n != m_n) {
        destroy();
        std::vector<uint32_t> idx;
        soupSurfaceIndices(n, idx);
        // GL_DYNAMIC_STORAGE_BIT：声明「这块缓冲的内容以后还会改」，之后才能用 glNamedBufferSubData 重传
        glCreateBuffers(1, &m_vbo);
        glNamedBufferStorage(m_vbo, bytes, vertices.data(), GL_DYNAMIC_STORAGE_BIT);
        glCreateBuffers(1, &m_ebo);
        glNamedBufferStorage(m_ebo, static_cast<GLsizeiptr>(idx.size() * sizeof(uint32_t)), idx.data(), 0);
        // 顶点格式：属性 0 位置、1 法线（和 gfx::Mesh 相同），多一个属性 2：水深（1 个 float）
        glCreateVertexArrays(1, &m_vao);
        glVertexArrayVertexBuffer(m_vao, 0, m_vbo, 0, sizeof(SoupVertex));
        glVertexArrayElementBuffer(m_vao, m_ebo);
        glEnableVertexArrayAttrib(m_vao, 0);
        glVertexArrayAttribFormat(m_vao, 0, 3, GL_FLOAT, GL_FALSE, offsetof(SoupVertex, pos));
        glVertexArrayAttribBinding(m_vao, 0, 0);
        glEnableVertexArrayAttrib(m_vao, 1);
        glVertexArrayAttribFormat(m_vao, 1, 3, GL_FLOAT, GL_FALSE, offsetof(SoupVertex, normal));
        glVertexArrayAttribBinding(m_vao, 1, 0);
        glEnableVertexArrayAttrib(m_vao, 2);
        glVertexArrayAttribFormat(m_vao, 2, 1, GL_FLOAT, GL_FALSE, offsetof(SoupVertex, depth));
        glVertexArrayAttribBinding(m_vao, 2, 0);
        m_n = n;
        m_indexCount = static_cast<int>(idx.size());
        return;
    }
    glNamedBufferSubData(m_vbo, 0, bytes, vertices.data());  // 三角形的连接方式不变，只换顶点
}

void SoupSurfaceGL::draw() const {
    if (!m_vao) return;
    glBindVertexArray(m_vao);
    glDrawElements(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr);
}

}  // namespace box
