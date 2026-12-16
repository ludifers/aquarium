#pragma once
// Small floating symbols (hearts, Zzz, !, ?) that drift up and fade out.
// Fixed-size pool: no allocation, oldest emote is recycled when full.
#include <array>
#include <cstdint>
#include "gfx.hpp"

enum class EmoteType : uint8_t { Heart, Z, Exclaim, Question };

class Emotes {
public:
    void spawn(EmoteType type, float x, float y);
    void update(float dt);
    void draw(gfx::Canvas& c) const;

private:
    struct Emote {
        EmoteType type;
        float x, y, vx, life, maxLife, phase;
        bool active;
    };
    std::array<Emote, 8> pool_{};
    uint8_t next_ = 0;
};
