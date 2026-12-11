#pragma once
#include "core/Graph.h"
#include "gen/Map.h"
#include "raylib.h"

namespace pf {

// Draws the map and searches in world space: one cell = cellSize_ pixels.
class Renderer {
public:
    void drawMap(const Map& m);                                          // W1  terrain colors
    void drawMarkers(const GridGraph& g, NodeId start, NodeId goal);     // W1  start / goal squares
    float cellSize() const { return cellSize_; }
private:
    float cellSize_ = 16.0f;
};

}
