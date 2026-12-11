#include "Renderer.h"

namespace pf {

namespace {
// Terrain colors (see the color table in the UI plan)
constexpr Color kGrass{120, 190, 110, 255};
constexpr Color kMud{140, 100, 60, 255};
constexpr Color kWater{70, 130, 200, 255};
constexpr Color kWall{35, 35, 40, 255};
constexpr Color kStart{40, 200, 80, 255};
constexpr Color kGoal{220, 50, 50, 255};

Color terrainColor(Terrain t) {
    switch (t) {
        case Terrain::Grass: return kGrass;
        case Terrain::Mud:   return kMud;
        case Terrain::Water: return kWater;
        default:             return kWall;
    }
}
}  // namespace

void Renderer::drawMap(const Map& m) {
    for (int y = 0; y < m.height(); ++y)
        for (int x = 0; x < m.width(); ++x)
            DrawRectangleV(Vector2{x * cellSize_, y * cellSize_}, Vector2{cellSize_, cellSize_},
                           terrainColor(m.at(x, y)));
}

void Renderer::drawMarkers(const GridGraph& g, NodeId start, NodeId goal) {
    // Inset squares, so a thin edge of the terrain still shows around them
    const float inset = cellSize_ * 0.15f;
    const float size = cellSize_ - 2 * inset;
    auto mark = [&](NodeId id, Color c) {
        if (id < 0 || id >= g.nodeCount()) return;
        auto [x, y] = g.cell(id);
        DrawRectangleV(Vector2{x * cellSize_ + inset, y * cellSize_ + inset}, Vector2{size, size}, c);
    };
    mark(start, kStart);
    mark(goal, kGoal);
}

}
