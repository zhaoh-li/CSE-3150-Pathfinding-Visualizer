#pragma once
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Map.h"
#include "geo/RoadGraphBuilder.h"
#include "problems/Problem.h"
#include "raylib.h"
#include <string>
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
                                                                         // W4  call inside the ImGui frame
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
    // W1  start drawing in map space, clipped to the map area. W4: in race mode, tile i of the
    //     grid (left to right, then down); every tile shares one camera, so they zoom and pan together.
    void beginWorld(int tile = 0);
    void endWorld();
    // W4  race mode: split the map area into this many tiles (1 = no split): up to 3 side by side,
    //     then a near-square grid (4 = 2 x 2, 5-6 = 3 x 2, 7-9 = 3 x 3, ...). Refits when the grid changes.
    void setTiles(int count);
    void drawDividers();                                                 // W4  the lines between the tiles
    // W4  a label in a tile's top-left corner (screen space): a title, a detail line and an
    //     optional badge line in color. Drawn with ImGui's font: call inside the ImGui frame.
    void drawRaceLabel(int tile, const std::string& title, const std::string& detail,
                       const std::string& badge, Color badgeColor);
    float cellSize() const { return cellSize_; }
private:
    Vector2 pointOf(const Graph& g, NodeId id) const;                    // W3  a node's position in the world
    float width(float gridCells, float roadPixels) const;                // W3  a line or marker size
    int viewWidth() const;                                               // W4  one tile's size (the whole map
    int viewHeight() const;                                              //     area when not split)
    Vector2 tileCorner(int tile) const;                                  // W4  a tile's top-left, screen space
    Vector2 localMouse(Vector2 mouse) const;                             // W4  a position in any tile as if in tile 0
    void drawLine(const Graph& g, const Path& p, float thickness, Color c, bool outline = true) const;
    Camera2D camera_{Vector2{0, 0}, Vector2{0, 0}, 0.0f, 1.0f};   // offset, target, rotation, zoom
    float cellSize_ = 16.0f;
    bool road_ = false;                                                  // W3  drawing a road map?
    float roadScale_ = 1.0f;                                             // W3  world pixels per meter
    Vector2 roadMin_{0, 0};                                              // W3  smallest x / y on the map
    Vector2 worldSize_{0, 0};                                            // W3  the map's size in world pixels
    float fitZoom_ = 1.0f;                                               // W3  the zoom fitView() picked; zoom
                                                                         //     limits are relative to it
    int cols_ = 1, rows_ = 1;                                            // W4  race mode's tile grid
};

}
