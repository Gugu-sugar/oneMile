#pragma once
#include <cstdint>

namespace core {

// 没有 --seed、回放文件头也没写 seed 时用的种子
constexpr std::uint64_t kDefaultSeed = 1;

// 带种子的伪随机数发生器 PCG32（O'Neill 2014，pcg-random.org 的 pcg32_srandom_r / pcg32_random_r）。
//
// 为什么不用标准库：std::mt19937 本身是确定的，但 std::uniform_real_distribution 等分布类的算法
// 由各家标准库自己实现，换编译器结果就可能不同，回放和城市布局都会变。所以发生器和「整数 → 浮点」
// 的映射都自己写，保证任何机器上同一种子得到同一串数（tech-spec §5「随机数与确定性」）。
//
// 原理：内部是一个 64 位线性同余发生器 state ← state·a + inc（a = 6364136223846793005），
// 输出时对旧 state 做「异或移位 + 按高 5 位旋转」的置换，把 LCG 低位周期短的毛病藏起来。周期 2^64。
// 用法：场景持有一个实例；fixedUpdate 里只用它，不用 rand()、random_device 或时钟（CLAUDE.md）。
class Pcg32 {
public:
    explicit Pcg32(std::uint64_t seed = kDefaultSeed, std::uint64_t stream = 54) { reseed(seed, stream); }

    void reseed(std::uint64_t seed, std::uint64_t stream = 54) {
        m_state = 0;
        m_inc = (stream << 1u) | 1u;  // 增量必须是奇数，LCG 才能取满周期
        next();
        m_state += seed;
        next();
    }

    // 均匀分布的 32 位整数
    std::uint32_t next() {
        const std::uint64_t old = m_state;
        m_state = old * 6364136223846793005ULL + m_inc;
        const auto xorshifted = static_cast<std::uint32_t>(((old >> 18u) ^ old) >> 27u);
        const auto rot = static_cast<std::uint32_t>(old >> 59u);
        return (xorshifted >> rot) | (xorshifted << ((0u - rot) & 31u));
    }

    // [0, bound) 的均匀整数，无偏：丢弃会造成取模偏差的那一小段（pcg32_boundedrand_r）
    std::uint32_t below(std::uint32_t bound) {
        if (bound <= 1) return 0;
        const std::uint32_t threshold = (0u - bound) % bound;
        for (;;) {
            const std::uint32_t r = next();
            if (r >= threshold) return r % bound;
        }
    }

    // [lo, hi] 的均匀整数（含两端）
    int intRange(int lo, int hi) { return hi <= lo ? lo : lo + static_cast<int>(below(static_cast<std::uint32_t>(hi - lo + 1))); }

    // [0, 1) 的均匀 double，53 位精度：取两个 32 位数的高 27 位和高 26 位拼起来（genrand_res53 的做法）
    double uniform() {
        const double a = static_cast<double>(next() >> 5u);
        const double b = static_cast<double>(next() >> 6u);
        return (a * 67108864.0 + b) * (1.0 / 9007199254740992.0);
    }
    double range(double lo, double hi) { return lo + (hi - lo) * uniform(); }
    bool chance(double p) { return uniform() < p; }

private:
    std::uint64_t m_state = 0, m_inc = 1;
};

}  // namespace core
