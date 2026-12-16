#include "emotes.hpp"

#include <cmath>

using namespace gfx;

namespace {
constexpr Color HEART = rgb(255, 80, 130);
constexpr Color TEXT  = rgb(255, 255, 255);
constexpr Color ALERT = rgb(255, 230, 60);
}  // namespace

void Emotes::spawn(EmoteType type, float x, float y)
{
    Emote& e = pool_[next_];
    next_ = (next_ + 1) % pool_.size();
    float life = (type == EmoteType::Z) ? 2.6f : 1.6f;
    e = {type, x, y, (type == EmoteType::Z) ? 6.0f : 0.0f, life, life, x * 0.1f, true};
}

void Emotes::update(float dt)
{
    for (auto& e : pool_) {
        if (!e.active) continue;
        e.life -= dt;
        if (e.life <= 0) { e.active = false; continue; }
        e.y -= 14.0f * dt;
        e.x += (e.vx + std::sin((e.maxLife - e.life) * 4.0f + e.phase) * 6.0f) * dt;
    }
}

void Emotes::draw(Canvas& c) const
{
    for (const auto& e : pool_) {
        if (!e.active || !c.overlaps(e.y - 12, e.y + 12)) continue;
        float age = 1.0f - e.life / e.maxLife;
        // Pop in quickly, fade out over the last 40% of life.
        float fade = age > 0.6f ? (1.0f - age) / 0.4f : 1.0f;
        float grow = std::min(1.0f, age * 6.0f);
        uint8_t a = static_cast<uint8_t>(255 * fade);

        switch (e.type) {
            case EmoteType::Heart: {
                float s = 4.0f * grow;
                c.fillCircle(e.x - s * 0.55f, e.y - s * 0.3f, s * 0.62f, HEART, a);
                c.fillCircle(e.x + s * 0.55f, e.y - s * 0.3f, s * 0.62f, HEART, a);
                c.fillTriangle(e.x - s * 1.15f, e.y - s * 0.05f, e.x + s * 1.15f, e.y - s * 0.05f,
                               e.x, e.y + s * 1.2f, HEART, a);
                break;
            }
            case EmoteType::Z: {
                int scale = age < 0.5f ? 1 : 2;   // Zs grow as they rise
                if (fade > 0.3f) c.text((int)e.x, (int)e.y, scale, TEXT, "Z");
                break;
            }
            case EmoteType::Exclaim:
                if (fade > 0.3f) c.text((int)e.x - 5, (int)e.y - 7, 2, ALERT, "!");
                break;
            case EmoteType::Question:
                if (fade > 0.3f) c.text((int)e.x - 5, (int)e.y - 7, 2, TEXT, "?");
                break;
        }
    }
}
