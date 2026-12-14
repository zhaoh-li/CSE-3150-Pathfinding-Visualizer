#pragma once
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Map.h"
#include "geo/RoadGraphBuilder.h"
#include "problems/Problem.h"
#include "raylib.h"
#include <vector>

namespace pf {

// Draws maps and searches in world space. On the grid, one cell = cellSize_ pixels. On a road
// map (W3), node x / y are meters, scaled so the whole map fits the start-size map area at zoom 1.
// Every drawing goes through pointOf(), so paths, legs, markers and stops work on both.
// The world never changes size with the window: the camera zooms and centres it to fit (fitView).
class Renderer {
public:
    void useGrid(const Map& m);                                          // W3  grid drawing; refits the view if
                                                                         //     coming from a road map or the size changed
    void useRoadMap(const Graph& g);                                     // W3  fit this road map, camera reset
    void drawMap(const Map& m);                                          // W1  terrain colors
    void drawGraph(const RoadMap& m);                                    // W3  roads over dimmer footpaths, blocked roads in red
    void drawCredit();                                                   // W3  "(c) OpenStreetMap", screen space
    void drawSearch(const Graph& g, const Pathfinder& pf);               // W1  a color per NodeState
    void drawMarkers(const Graph& g, NodeId start, NodeId goal);         // W1  start / goal (-1 = not drawn)
    void drawStops(const Graph& g, const std::vector<NodeId>& stops);    // W2  numbered circles
    Vector2 screenToWorld(Vector2 mouse) const;                          // W2  for clicks
    Vector2 worldToRoad(Vector2 world) const;                            // W3  world -> road map meters
    void drawPath(const Graph& g, const Path& p);                        // W2  a line through a finished path
    // W2  legs, one color each; W3: + MST edges, nested widths, and highlight = one leg drawn bold over
    //     faded others (-1 = none)
    void drawResult(const Graph& g, const ProblemResult& r, int highlight = -1);
    void updateCamera();                                                 // W1  pan + zoom (call only when
                                                                         //     the mouse is over the map)
    void fitView();                                                      // W3  whole map centred in the map area
                                                                         //     (zoom and pan reset); on resize too
    void beginWorld();                                                   // W1  start drawing in map space:
    void endWorld();                                                     //     clipped to the map area
    float cellSize() const { return cellSize_; }
private:
    Vector2 pointOf(const Graph& g, NodeId id) const;                    // W3  a node's position in the world
    float width(float gridCells, float roadPixels) const;                // W3  a line or marker size
    void drawLine(const Graph& g, const Path& p, float thickness, Color c, bool outline = true) const;
    Camera2D camera_{Vector2{0, 0}, Vector2{0, 0}, 0.0f, 1.0f};   // offset, target, rotation, zoom
    float cellSize_ = 16.0f;
    bool road_ = false;                                                  // W3  drawing a road map?
    float roadScale_ = 1.0f;                                             // W3  world pixels per meter
    Vector2 roadMin_{0, 0};                                              // W3  smallest x / y on the map
    Vector2 worldSize_{0, 0};                                            // W3  the map's size in world pixels
    float fitZoom_ = 1.0f;                                               // W3  the zoom fitView() picked; zoom
                                                                         //     limits are relative to it
};

}
