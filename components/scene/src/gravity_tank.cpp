#include "gravity_tank.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>

using namespace gfx;

namespace {
constexpr float PI = 3.14159265f, TWO_PI = 6.2831853f;
constexpr float W_F = GravityTank::W, H_F = GravityTank::H;
constexpr float CX = GravityTank::W * 0.5f, CY = GravityTank::H * 0.5f;

// ---- fluid (tuned with a PC prototype of the same algorithm) ----
constexpr float SP = 14.5f;              // particle spacing at rest (px)
constexpr float HR = 2.0f * SP;          // interaction radius h
constexpr float HR2 = HR * HR;
constexpr float FILL = 0.95f;            // initial block height (settles a bit lower)
constexpr float G_PX = 700.0f;           // px/s^2 per g
constexpr float REST_DENSITY_SCALE = 0.85f;   // < 1: water takes up more room (higher level)
constexpr int ITERS = 4;                 // solver iterations (2 let the water compress ~1.8x)
constexpr float EPS = 0.05f;             // constraint relaxation
constexpr float XSPH = 0.05f;            // viscosity: smooths the flow
constexpr int INTERIOR_NB = 10;          // neighbours at which a particle counts as inside the water
constexpr float MAX_PULL = 0.06f;        // how far below rest density interior water pulls back
constexpr float SCORR_K = 0.1f;          // anti-clumping (artificial pressure)
constexpr float WALL = 2.0f;             // particle margin to the glass
constexpr float MAX_SPEED = 900.0f;
constexpr float KICK_SOFT = 120.0f;      // px/s of solver kick kept in full
constexpr float KICK_KEEP = 0.35f;       // share kept of any kick beyond that (impact damping)      // px/s safety clamp

// 2D kernels: poly6 for density, spiky gradient for pushes.
constexpr float POLY6 = 4.0f / (PI * HR2 * HR2 * HR2 * HR2);
constexpr float SPIKY = -30.0f / (PI * HR2 * HR2 * HR);
inline float w6(float r2) { const float d = HR2 - r2; return POLY6 * d * d * d; }

// The glass as mirrored water: a particle at distance d from a wall sees a ghost
// of itself 2d away on the other side. Without this, water pressed against the
// glass packs into a thin layer that nothing pushes back, and on a slow tilt it
// stays stuck to the wall as a line. Calls f(nx, ny, r) per nearby wall, with
// (nx, ny) = the unit push direction away from that wall, r = distance to ghost.
template <typename F>
inline void forWalls(float x, float y, F&& f)
{
    if (2 * x < HR) f(1.0f, 0.0f, 2 * x);
    if (2 * (W_F - x) < HR) f(-1.0f, 0.0f, 2 * (W_F - x));
    if (2 * y < HR) f(0.0f, 1.0f, 2 * y);
    if (2 * (H_F - y) < HR) f(0.0f, -1.0f, 2 * (H_F - y));
}
// Fast 1/sqrt (one Newton step, ~0.2% error): float divide and sqrt are slow
// on this core, and the solver needs 1/r for every particle pair.
inline float rsqrt(float x)
{
    float y;
    uint32_t i;
    std::memcpy(&i, &x, 4);
    i = 0x5f3759df - (i >> 1);
    std::memcpy(&y, &i, 4);
    return y * (1.5f - 0.5f * x * y * y);
}
constexpr float W_SELF = POLY6 * HR2 * HR2 * HR2;
const float W_DQ = w6(0.04f * HR2);      // kernel at 0.2 h, for the anti-clumping term

// ---- drawing field (one value per 4x4 px, interpolated when drawn) ----
constexpr float BLOB_R = SP * 1.45f;     // splat radius (px)
constexpr int BLOB_C = 6;                // splat radius in 4 px cells
constexpr int CELL = 4;
constexpr uint16_t WET = 450;            // field threshold (blob peak = 1000)
constexpr uint16_t SURF_BAND = 420;      // field values just above WET = lit surface rim
// ---- whitewater ----
constexpr float FOAM_DV = 60.0f;         // px/s of solver kick that counts as calm
constexpr float FOAM_GAIN = 1.0f / 350;  // foam per px/s of impact beyond that
constexpr float FOAM_DECAY = 1.4f;       // 1/s
constexpr int SPRAY_NB = 3;              // fewer neighbours than this = flying spray

// ---- palettes ----
// Deep ocean: rich navy water deepening to indigo under pale misty air.
constexpr Color WATER_TOP = rgb(70, 140, 225), WATER_DEEP = rgb(30, 55, 150);
constexpr Color NIGHT_TOP = rgb(12, 22, 56), NIGHT_DEEP = rgb(2, 5, 18);   // night: dark water
constexpr Color NIGHT_SURFACE = rgb(60, 80, 140);
constexpr Color AIR = rgb(200, 212, 226), NIGHT_AIR = rgb(18, 22, 38);
constexpr Color STAR = rgb(255, 250, 220);
constexpr Color SURFACE = rgb(130, 175, 230), FOAM = rgb(232, 240, 252);

uint16_t g_blob[2 * BLOB_C + 1][2 * BLOB_C + 1];   // splat weights by cell offset
}  // namespace

void GravityTank::init(uint32_t seed)
{
    rng_ = Rng(seed);

    // Water starts as a hexagonal block at the bottom.
    n_ = 0;
    int row = 0;
    for (float y = H - SP * 0.5f; y > H * (1 - FILL) && n_ < MAXP; y -= SP * 0.866f, row++) {
        for (float x = SP * 0.5f + (row & 1 ? SP * 0.5f : 0); x < W - SP * 0.5f && n_ < MAXP; x += SP) {
            x_[n_] = px_[n_] = x;
            y_[n_] = py_[n_] = y;
            vx_[n_] = vy_[n_] = 0;
            n_++;
        }
    }
    // Rest density = density of that ideal lattice (the densest particle).
    findNeighbours();
    {
        static float rho[MAXP];
        for (int i = 0; i < n_; i++) rho[i] = W_SELF;
        for (int i = 0; i < n_; i++)
            for (int k = 0; k < nbCount_[i]; k++) {
                const int j = nb_[i][k];
                const float dx = px_[i] - px_[j], dy = py_[i] - py_[j];
                const float w = w6(dx * dx + dy * dy);
                rho[i] += w; rho[j] += w;
            }
        // Settle a little less tightly than the start lattice, so the same water
        // stands higher in the tank (the solver never quite reaches rest density).
        rho0_ = *std::max_element(rho, rho + n_) * REST_DENSITY_SCALE;
    }

    for (int dy = -BLOB_C; dy <= BLOB_C; dy++)
        for (int dx = -BLOB_C; dx <= BLOB_C; dx++) {
            const float d2 = (dx * dx + dy * dy) * float(CELL * CELL) / (BLOB_R * BLOB_R);
            g_blob[dy + BLOB_C][dx + BLOB_C] = d2 < 1 ? static_cast<uint16_t>(1000 * (1 - d2) * (1 - d2)) : 0;
        }
    buildField(fields_[0], foamFields_[0]);
    std::memcpy(fields_[1], fields_[0], sizeof fields_[0]);
    std::memcpy(foamFields_[1], foamFields_[0], sizeof foamFields_[0]);
    applyPalette();
    // Night sky: fixed star positions anywhere on screen; only the ones in air show.
    for (auto& s : stars_) s = {rng_.range(4.0f, W - 4.0f), rng_.range(4.0f, H - 4.0f), rng_.range(0.0f, TWO_PI), rng_.range(0.6f, 1.0f)};
}

float GravityTank::upAngle() const { return std::atan2(upX_, -upY_); }

void GravityTank::debugStats(char* out, int len) const
{
    float my = 0, mx = 0, miny = 1e9f, maxy = -1e9f, vmax = 0, rmin = 1e9f, rmax = 0, nbAvg = 0;
    for (int i = 0; i < n_; i++) {
        mx += x_[i]; my += y_[i];
        miny = std::min(miny, y_[i]); maxy = std::max(maxy, y_[i]);
        vmax = std::max(vmax, std::hypot(vx_[i], vy_[i]));
        rmin = std::min(rmin, lam_[i]); rmax = std::max(rmax, lam_[i]);
        nbAvg += nbTotal_[i];
    }
    int wetCells = 0;
    const uint16_t* f = field();
    for (int i = 0; i < FW * FH; i++) wetCells += f[i] >= WET;
    snprintf(out, len, "n=%d mean=(%.0f,%.0f) y=[%.0f..%.0f] vmax=%.0f lam=[%.3g..%.3g] nb=%.1f wet=%d/%d rho0=%.3g up=(%.2f,%.2f)",
             n_, mx / n_, my / n_, miny, maxy, vmax, rmin, rmax, nbAvg / n_, wetCells, FW * FH, rho0_, upX_, upY_);
}

// Counting sort of particles into grid cells, then each particle collects the
// neighbours within h from its own and the 8 surrounding cells. Each pair is
// stored once (under the lower index) and the solver applies it to both
// particles: half the pair math of a full list.
void GravityTank::findNeighbours()
{
    static uint16_t cellOf[MAXP];
    uint16_t count[GCW * GCH] = {};
    for (int i = 0; i < n_; i++) {
        const int cx = std::clamp(static_cast<int>(px_[i] / HR), 0, GCW - 1);
        const int cy = std::clamp(static_cast<int>(py_[i] / HR), 0, GCH - 1);
        cellOf[i] = cy * GCW + cx;
        count[cellOf[i]]++;
    }
    cellStart_[0] = 0;
    for (int c = 0; c < GCW * GCH; c++) cellStart_[c + 1] = cellStart_[c] + count[c];
    uint16_t fill[GCW * GCH];
    std::memcpy(fill, cellStart_, sizeof fill);
    for (int i = 0; i < n_; i++) sorted_[fill[cellOf[i]]++] = i;

    std::memset(nbTotal_, 0, sizeof nbTotal_);
    for (int i = 0; i < n_; i++) {
        const int cx = cellOf[i] % GCW, cy = cellOf[i] / GCW;
        int k = 0;
        for (int gy = std::max(cy - 1, 0); gy <= std::min(cy + 1, GCH - 1); gy++)
            for (int gx = std::max(cx - 1, 0); gx <= std::min(cx + 1, GCW - 1); gx++) {
                const int c = gy * GCW + gx;
                for (int s = cellStart_[c]; s < cellStart_[c + 1] && k < MAXN; s++) {
                    const int j = sorted_[s];
                    if (j <= i) continue;
                    const float dx = px_[i] - px_[j], dy = py_[i] - py_[j];
                    if (dx * dx + dy * dy < HR2) {
                        nb_[i][k++] = j;
                        nbTotal_[i]++; nbTotal_[j]++;
                    }
                }
            }
        nbCount_[i] = k;
    }
}

void GravityTank::stepFluid(float dt, float gx, float gy)
{
    static float dX[MAXP], dY[MAXP], rho[MAXP], sgx[MAXP], sgy[MAXP], sum2[MAXP];

    // 1) gravity, predict positions
    for (int i = 0; i < n_; i++) {
        vx_[i] += gx * dt;
        vy_[i] += gy * dt;
        px_[i] = std::clamp(x_[i] + vx_[i] * dt, WALL, W - WALL);
        py_[i] = std::clamp(y_[i] + vy_[i] * dt, WALL, H - WALL);
    }
    findNeighbours();

    const float obX = obX_.load(), obY = obY_.load(), obR = obR_.load();
    // 2) make it incompressible: Jacobi iterations of the density constraint
    const float invRho0 = 1.0f / rho0_, invWdq = 1.0f / W_DQ;
    for (int it = 0; it < ITERS; it++) {
        for (int i = 0; i < n_; i++) {
            rho[i] = W_SELF; sgx[i] = sgy[i] = sum2[i] = 0;
            forWalls(px_[i], py_[i], [&](float nx, float ny, float r) {
                rho[i] += w6(r * r);
                const float g = SPIKY * (HR - r) * (HR - r) * invRho0;   // |grad| (dx/r cancels to the normal)
                sgx[i] += g * nx; sgy[i] += g * ny;
                sum2[i] += g * g;
            });
        }
        for (int i = 0; i < n_; i++) {
            const float xi = px_[i], yi = py_[i];
            for (int k = 0; k < nbCount_[i]; k++) {
                const int j = nb_[i][k];
                const float dx = xi - px_[j], dy = yi - py_[j];
                const float r2 = dx * dx + dy * dy;
                if (r2 >= HR2) continue;
                const float w = w6(r2);   // stacked neighbours still count as crowding
                rho[i] += w; rho[j] += w;
                if (r2 < 1e-6f) continue;
                const float ir = rsqrt(r2), r = r2 * ir;
                const float g = SPIKY * (HR - r) * (HR - r) * ir * invRho0;
                sgx[i] += g * dx; sgy[i] += g * dy;
                sgx[j] -= g * dx; sgy[j] -= g * dy;
                const float g2 = g * g * r2;
                sum2[i] += g2; sum2[j] += g2;
            }
        }
        // Surface particles only push (never pull): they have fewer neighbours,
        // and letting them pull would clump the surface into droplets. Particles
        // deep inside may pull a little, so holes torn open by a big fall close
        // up again instead of staying as gaps in the water.
        for (int i = 0; i < n_; i++) {
            const float minC = nbTotal_[i] >= INTERIOR_NB ? -MAX_PULL : 0.0f;
            lam_[i] = -std::max(rho[i] * invRho0 - 1, minC) / (sgx[i] * sgx[i] + sgy[i] * sgy[i] + sum2[i] + EPS);
        }

        for (int i = 0; i < n_; i++) {
            dX[i] = dY[i] = 0;
            const float li = lam_[i];
            forWalls(px_[i], py_[i], [&](float nx, float ny, float r) {
                const float s = 2 * li * SPIKY * (HR - r) * (HR - r) * invRho0;   // ghost shares i's lambda
                dX[i] += s * nx; dY[i] += s * ny;
            });
        }
        for (int i = 0; i < n_; i++) {
            const float xi = px_[i], yi = py_[i], li = lam_[i];
            for (int k = 0; k < nbCount_[i]; k++) {
                const int j = nb_[i][k];
                const float dx = xi - px_[j], dy = yi - py_[j];
                const float r2 = dx * dx + dy * dy;
                if (r2 >= HR2) continue;
                if (r2 < 0.01f) {
                    // Two particles stacked on one spot (pinned into a corner by
                    // the wall clamp) have no direction to push along and would
                    // stay merged for ever: water slowly vanished with each turn.
                    // Split them along a direction fixed per pair.
                    const float a = ((i * 37 + j * 11) & 63) * (TWO_PI / 64);
                    const float s = 0.125f * SP;
                    const float ux = std::cos(a) * s, uy = std::sin(a) * s;
                    dX[i] += ux; dY[i] += uy; dX[j] -= ux; dY[j] -= uy;
                    continue;
                }
                const float ir = rsqrt(r2), r = r2 * ir;
                const float q = w6(r2) * invWdq, q2 = q * q;
                const float s = (li + lam_[j] - SCORR_K * q2 * q2) * SPIKY * (HR - r) * (HR - r) * ir * invRho0;
                dX[i] += s * dx; dY[i] += s * dy;
                dX[j] -= s * dx; dY[j] -= s * dy;
            }
        }
        for (int i = 0; i < n_; i++) {
            float x = std::clamp(px_[i] + dX[i], WALL, W - WALL);
            float y = std::clamp(py_[i] + dY[i], WALL, H - WALL);
            // the octopus: water flows around it
            const float ox = x - obX, oy = y - obY, d2 = ox * ox + oy * oy;
            if (d2 < obR * obR && d2 > 1e-4f) {
                const float s = obR * rsqrt(d2);
                x = obX + ox * s; y = obY + oy * s;
            }
            px_[i] = x; py_[i] = y;
        }
    }

    // The solver's kick (corrected minus free-fall velocity) is how hard a
    // particle was hit: hard hits and airborne spray turn white, then settle.
    const float foamKeep = std::exp(-FOAM_DECAY * dt);
    for (int i = 0; i < n_; i++) {
        float nvx = std::clamp((px_[i] - x_[i]) / dt, -MAX_SPEED, MAX_SPEED);
        float nvy = std::clamp((py_[i] - y_[i]) / dt, -MAX_SPEED, MAX_SPEED);
        const float kx = nvx - vx_[i], ky = nvy - vy_[i];
        const float kick = std::sqrt(kx * kx + ky * ky);
        // Hard landings: the solver resolves a big overlap in one step, which
        // would launch the water back out (the middle of a falling mass split
        // apart). Real water soaks up most of that, so keep only part of a
        // large kick as velocity; the position correction itself stays.
        if (kick > KICK_SOFT) {
            const float keep = KICK_SOFT / kick + (1 - KICK_SOFT / kick) * KICK_KEEP;
            nvx = vx_[i] + kx * keep; nvy = vy_[i] + ky * keep;
        }
        float f = foam_[i] * foamKeep + std::max(kick - FOAM_DV, 0.0f) * FOAM_GAIN;
        if (nbTotal_[i] < SPRAY_NB) f = std::max(f, 0.7f);
        foam_[i] = std::min(f, 1.0f);
        vx_[i] = nvx; vy_[i] = nvy;
    }
    // 3) a touch of viscosity (XSPH), commit
    for (int i = 0; i < n_; i++) dX[i] = dY[i] = 0;
    for (int i = 0; i < n_; i++) {
        for (int k = 0; k < nbCount_[i]; k++) {
            const int j = nb_[i][k];
            const float dx = px_[i] - px_[j], dy = py_[i] - py_[j];
            const float r2 = dx * dx + dy * dy;
            if (r2 >= HR2) continue;
            const float w = w6(r2) * (1.0f / W_SELF);
            const float ax = (vx_[j] - vx_[i]) * w, ay = (vy_[j] - vy_[i]) * w;
            dX[i] += ax; dY[i] += ay; dX[j] -= ax; dY[j] -= ay;
        }
    }
    for (int i = 0; i < n_; i++) {
        vx_[i] += XSPH * dX[i];
        vy_[i] += XSPH * dY[i];
        x_[i] = px_[i];
        y_[i] = py_[i];
    }
}

void GravityTank::buildField(uint16_t* field, uint8_t* foam)
{
    std::memset(field, 0, sizeof fields_[0]);
    std::memset(foam, 0, sizeof foamFields_[0]);
    for (int i = 0; i < n_; i++) {
        const int cx = static_cast<int>(x_[i]) / CELL, cy = static_cast<int>(y_[i]) / CELL;
        if (foam_[i] > 0.04f) {   // small soft splat (3x3 cells, centre heavy)
            const int a = static_cast<int>(foam_[i] * 255);
            for (int dy = -1; dy <= 1; dy++) {
                const int y = cy + dy;
                if (y < 0 || y >= FH) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    const int x = cx + dx;
                    if (x < 0 || x >= FW) continue;
                    const int v = foam[y * FW + x] + (dx || dy ? a >> 2 : a >> 1);
                    foam[y * FW + x] = v > 255 ? 255 : v;
                }
            }
        }
        for (int dy = -BLOB_C; dy <= BLOB_C; dy++) {
            const int y = cy + dy;
            if (y < 0 || y >= FH) continue;
            uint16_t* row = field + y * FW;
            const uint16_t* w = g_blob[dy + BLOB_C];
            for (int dx = -BLOB_C; dx <= BLOB_C; dx++) {
                const int x = cx + dx;
                if (x < 0 || x >= FW || !w[dx + BLOB_C]) continue;
                const uint32_t v = row[x] + w[dx + BLOB_C];
                row[x] = v > 65535 ? 65535 : v;
            }
        }
    }
}

bool GravityTank::wet(float x, float y) const
{
    const int cx = static_cast<int>(x) / CELL, cy = static_cast<int>(y) / CELL;
    if (x < 0 || y < 0 || cx >= FW || cy >= FH) return false;
    return field()[cy * FW + cx] >= WET;
}

float GravityTank::waterDepth(float x, float y) const
{
    if (!wet(x, y)) return -1;
    for (float d = 3; d < 90; d += 3)
        if (!wet(x + upX_ * d, y + upY_ * d)) return d;
    return 90;
}

float GravityTank::submerged(float x, float y, float r) const
{
    int in = 0;
    for (int k = 0; k < 8; k++) {
        const float a = k * (TWO_PI / 8);
        in += wet(x + std::cos(a) * r, y + std::sin(a) * r);
    }
    return in / 8.0f;
}

bool GravityTank::flowAt(float x, float y, float r, float& vx, float& vy) const
{
    const int c0x = std::clamp(static_cast<int>((x - r) / HR), 0, GCW - 1), c1x = std::clamp(static_cast<int>((x + r) / HR), 0, GCW - 1);
    const int c0y = std::clamp(static_cast<int>((y - r) / HR), 0, GCH - 1), c1y = std::clamp(static_cast<int>((y + r) / HR), 0, GCH - 1);
    float sx = 0, sy = 0;
    int n = 0;
    for (int gy = c0y; gy <= c1y; gy++)
        for (int gx = c0x; gx <= c1x; gx++) {
            const int c = gy * GCW + gx;
            for (int s = cellStart_[c]; s < cellStart_[c + 1]; s++) {
                const int j = sorted_[s];
                const float dx = x_[j] - x, dy = y_[j] - y;
                if (dx * dx + dy * dy < r * r) { sx += vx_[j]; sy += vy_[j]; n++; }
            }
        }
    if (!n) return false;
    vx = sx / n; vy = sy / n;
    return true;
}

// Shake splash: share of particles kicked per second, and kick speed (px/s per g).
constexpr float AGIT_RATE = 6.0f;
constexpr float AGIT_SPEED = 170.0f;
// Shake gravity flips: how often it jumps (s) and how strong it is (x normal).
constexpr float FLIP_EVERY = 0.1f;
constexpr float FLIP_G = 1.3f;

void GravityTank::simulate(float dt, float gravX, float gravY, float accelX, float accelY)
{
    // Effective gravity the water feels: real gravity minus the hand's acceleration.
    const float ex = gravX - accelX, ey = gravY - accelY;
    // Shaken: fling water every which way. Each step some particles get a kick
    // in a random direction, and the kicks are shared by little clumps (by
    // position) so the water breaks into splashes rather than fizzing.
    if (agitation_ > 0) {
        const float pick = std::min(1.0f, AGIT_RATE * dt);
        const float ang0 = splashRng_.uniform() * 6.2831853f;
        for (int i = 0; i < n_; i++) {
            if (splashRng_.uniform() > pick) continue;
            const int cell = static_cast<int>(x_[i] / 40) * 7 + static_cast<int>(y_[i] / 40) * 13;
            const float ang = ang0 + cell * 2.39996f + (splashRng_.uniform() - 0.5f) * 1.2f;
            const float sp = AGIT_SPEED * agitation_ * (0.5f + splashRng_.uniform());
            vx_[i] += std::cos(ang) * sp;
            vy_[i] += std::sin(ang) * sp;
        }
    }
    // Shaken: gravity goes haywire. Every so often it jumps to a new direction
    // (down, up or either side, never the same twice in a row), so the water is thrown up to the
    // ceiling, across the tank and back; it eases back to normal afterwards.
    if (agitation_ > 0) {
        flipTimer_ -= dt;
        if (flipTimer_ <= 0) {
            flipTimer_ = FLIP_EVERY;   // a new direction every 0.1 s
            const float base = std::atan2(ey, ex);
            // down / side / up / other side: any of the three it isn't already
            const int pick = (lastFlip_ + 1 + static_cast<int>(splashRng_.uniform() * 3)) % 4;
            lastFlip_ = pick;
            const float off = pick * 1.5707963f;
            flipAngle_ = base + off + (splashRng_.uniform() - 0.5f) * 0.8f;
        }
    } else {
        flipTimer_ = 0;
    }
    const float flipTarget = agitation_ > 0 ? 1.0f : 0.0f;
    flipMix_ += (flipTarget - flipMix_) * std::min(1.0f, dt * (flipTarget > flipMix_ ? 12.0f : 3.0f));
    float gx = ex, gy = ey;
    if (flipMix_ > 0.001f) {
        const float g = std::max(1.0f, std::hypot(ex, ey)) * FLIP_G;
        gx = ex + (std::cos(flipAngle_) * g - ex) * flipMix_;
        gy = ey + (std::sin(flipAngle_) * g - ey) * flipMix_;
    }
    stepFluid(std::min(dt, 1.0f / 25), gx * G_PX, gy * G_PX);
    const int back = 1 - front_.load();
    buildField(fields_[back], foamFields_[back]);
    front_.store(back, std::memory_order_release);
}

void GravityTank::update(float dt, float gravX, float gravY, float accelX, float accelY)
{
    // Day/night: brightening is quick (lamp on), dimming slow.
    const float rate = daylightTarget_ > daylight_ ? 3.0f : 0.35f;
    daylight_ += (daylightTarget_ - daylight_) * (1.0f - std::exp(-rate * dt));
    if (std::fabs(daylight_ - appliedDaylight_) > 0.004f) applyPalette();
    time_ += dt;

    // Effective gravity the water feels: real gravity minus the hand's acceleration.
    const float ex = gravX - accelX, ey = gravY - accelY;
    const float len = std::hypot(ex, ey);
    if (len > 0.2f) { upX_ = -ex / len; upY_ = -ey / len; }

}

void GravityTank::applyPalette()
{
    appliedDaylight_ = daylight_;
    const float n = 1.0f - daylight_;
    const Color top = lerp(WATER_TOP, NIGHT_TOP, n), deep = lerp(WATER_DEEP, NIGHT_DEEP, n);
    for (size_t i = 0; i < waterLut_.size(); i++) waterLut_[i] = lerp(top, deep, i / float(waterLut_.size() - 1));
    air_ = lerp(AIR, NIGHT_AIR, n);
    surface_ = lerp(SURFACE, NIGHT_SURFACE, n);
    foamCol_ = lerp(FOAM, NIGHT_SURFACE, n * 0.8f);
    caustic_ = lerp(rgb(130, 190, 245), NIGHT_TOP, n);
}

void GravityTank::draw(Canvas& c)
{
    // The field is 4x4 px per value; each 2x2 screen cell interpolates it
    // bilinearly, so the water's edge is smooth at the scene's pixel size.
    // Water colour darkens toward wherever gravity points (deeper water), so
    // the shading follows the water around as the tank turns.
    const float dnx = -upX_, dny = -upY_;
    const float scale = 63.0f / 400.0f;
    for (int y = c.y0 & ~1; y < c.y1(); y += 2) {
        const float fyf = (y + 1) / float(CELL) - 0.5f;
        const int fy0 = std::clamp(static_cast<int>(std::floor(fyf)), 0, FH - 1), fy1 = std::min(fy0 + 1, FH - 1);
        const int ty = static_cast<int>(std::clamp(fyf - fy0, 0.0f, 1.0f) * 256);
        const uint16_t* f0 = field() + fy0 * FW;
        const uint16_t* f1 = field() + fy1 * FW;
        const bool row0 = y >= c.y0, row1 = y + 1 < c.y1();
        uint16_t* r0 = c.row(y);
        uint16_t* r1 = r0 + c.width;
        const uint8_t* fm = foamField() + std::clamp((y + 1) / CELL, 0, FH - 1) * FW;
        const int ct = static_cast<int>(time_ * 40);
        float proj = ((1 - CX) * dnx + (y + 1 - CY) * dny + 200.0f) * scale;
        const float dproj = 2 * dnx * scale;
        for (int x = 0; x < W; x += 2, proj += dproj) {
            // cell centres are at 2,6,10..: screen x+1 maps to (x+1)/4 - 0.5
            const int fxq = ((x + 1) * 64) - 128;            // in 1/256 cells
            const int fx0 = std::clamp(fxq >> 8, 0, FW - 1), fx1 = std::min(fx0 + 1, FW - 1);
            const int tx = std::clamp(fxq - (fx0 << 8), 0, 256);
            const int top = f0[fx0] * (256 - tx) + f0[fx1] * tx;
            const int bot = f1[fx0] * (256 - tx) + f1[fx1] * tx;
            const int v = (top * (256 - ty) + bot * ty) >> 16;
            Color col = air_;
            if (v >= WET) {
                const int depth = std::clamp(static_cast<int>(proj), 0, 63);
                col = waterLut_[depth];
                if (v < WET + SURF_BAND) {
                    col = surface_;   // lit rim where the water meets air
                } else if (depth < 30) {
                    // Caustics: two drifting interference patterns; where both
                    // peak, light is focused. Fades out with depth.
                    const int a = ((x * 5 + y * 3 + ct) & 127) - 64, b = ((x * 3 - y * 5 - ct * 3 / 4) & 127) - 64;
                    const int k = 4096 - a * a - b * b;   // bright where both near 0
                    if (k > 3000) col = blend(col, caustic_, static_cast<uint8_t>((k - 3000) * (30 - depth) >> 8));
                }
                const int fv = fm[x >> 2];
                if (fv > 20) col = blend(col, foamCol_, static_cast<uint8_t>(std::min(fv, 220)));
            }
            if (row0) { r0[x] = col; r0[x + 1] = col; }
            if (row1) { r1[x] = col; r1[x + 1] = col; }
        }
    }

    // Night: the sky behind the tank fills with stars, fixed on the screen and
    // gently twinkling; they fade in as the light goes. Day: plain bright sky.
    // They only show in air, never over the water.
    const float night = std::clamp((0.7f - daylight_) / 0.5f, 0.0f, 1.0f);
    for (const auto& s : stars_) {
        if (night <= 0) break;
        if (!c.overlaps(s.y - 2, s.y + 2) || wet(s.x, s.y)) continue;
        const float tw = 0.6f + 0.4f * std::sin(time_ * 1.7f + s.phase);
        const uint8_t a = static_cast<uint8_t>(255 * night * tw * s.bright);
        c.fillRect(static_cast<int>(s.x) & ~1, static_cast<int>(s.y) & ~1, 2, 2, blend(air_, STAR, a));
    }
}
