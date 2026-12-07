#include "TerrainBrush.h"
#include <algorithm>
#include <cstdint>

namespace pf {
void TerrainBrush::setTerrain(Terrain t) { terrain_ = t; }
void TerrainBrush::setRadius(int r) { radius_ = std::max(0, r); }
void TerrainBrush::paint(Map& m, int x, int y) {
    using I = std::int64_t;
    I r = radius_;
    I left = std::max<I>(0, I(x) - r), right = std::min<I>(m.width() - 1, I(x) + r);
    I top = std::max<I>(0, I(y) - r), bottom = std::min<I>(m.height() - 1, I(y) + r);
    for (I py = top; py <= bottom; ++py)
        for (I px = left; px <= right; ++px) {
            I dx = px - x, dy = py - y;
            if (dx * dx <= r * r - dy * dy)
                m.set(static_cast<int>(px), static_cast<int>(py), terrain_);
        }
}
}
