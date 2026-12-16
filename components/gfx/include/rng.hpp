#pragma once
// Small, fast deterministic PRNG (xorshift32). Seeded from the hardware RNG at
// boot for variety, or with a fixed seed to reproduce a bug exactly.
#include <cstdint>

class Rng {
public:
    explicit Rng(uint32_t seed = 0x12345678u) : s_(seed ? seed : 1u) {}

    uint32_t next()
    {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 17;
        s_ ^= s_ << 5;
        return s_;
    }
    float uniform() { return (next() >> 8) * (1.0f / 16777216.0f); }           // [0,1)
    float range(float lo, float hi) { return lo + (hi - lo) * uniform(); }
    int range(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<uint32_t>(hi - lo + 1)); }
    bool chance(float p) { return uniform() < p; }

private:
    uint32_t s_;
};
