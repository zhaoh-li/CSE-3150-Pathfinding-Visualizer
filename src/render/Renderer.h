#pragma once
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Map.h"
#include "problems/Problem.h"
#include "raylib.h"
#include <vector>

namespace pf {

// Draws the map and searches in world space: one cell = cellSize_ pixels.
class Renderer {
public:
    void drawMap(const Map& m);                                          // W1  terrain colors
    void drawSearch(const Graph& g, const Pathfinder& pf);               // W1  a color per NodeState
    void drawMarkers(const GridGraph& g, NodeId start, NodeId goal);     // W1  start / goal squares
    void drawStops(const GridGraph& g, const std::vector<NodeId>& stops);   // W2  numbered circles
    Vector2 screenToWorld(Vector2 mouse) const;                          // W2  for clicks
    void drawPath(const Graph& g, const Path& p);                        // W2  a line through a finished path
    void drawResult(const Graph& g, const ProblemResult& r);             // W2  legs, one color each; W3: + MST edges
    void updateCamera();                                                 // W1  pan + zoom (call only when
                                                                         //     the mouse is over the map)
    void beginWorld();                                                   // W1  start drawing in map space:
    void endWorld();                                                     //     clipped to the map area
    float cellSize() const { return cellSize_; }
private:
    Camera2D camera_{Vector2{0, 0}, Vector2{0, 0}, 0.0f, 1.0f};   // offset, target, rotation, zoom
    float cellSize_ = 16.0f;
};

}
