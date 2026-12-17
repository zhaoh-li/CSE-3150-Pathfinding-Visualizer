#pragma once
#include "Layout.h"
#include "RaceView.h"
#include "Renderer.h"
#include "EditorPanel.h"
#include "UI.h"
#include "editor/TerrainBrush.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Generator.h"
#include "gen/Map.h"
#include "geo/RoadGraphBuilder.h"
#include "problems/Problem.h"
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace pf {

// Owns everything and connects every part. Members are added in the week (and part) they're used.
class App {
public:
    void run();                                    // W1  open the window, loop until closed
private:
    void handleInput();                            // W1
    void update();                                 // W1
    void draw();                                   // W1
    void newGridMap();                             // W1  generator -> map_ -> graph_
    void restartSearch();                          // W1  new pathfinder for the chosen algorithm, paused at the start
    void finishSearch();                           // W1  the search ended: mark it done and pause
    void pausePlayback();                          // W1  stop playing (the search itself stays as it is)
    SearchStatus searchStatus() const;             // W1  for the panel's status line
    void clearResult();                            // W2  drops a problem mode's result (it no longer fits)
    void solveProblem();                           // W2  runs the chosen problem mode once
    RunStats shownStats() const;                   // W2  the numbers for the panel, in either mode
    std::optional<std::pair<int, int>> cellUnderMouse() const;   // W2  the cell under the mouse, if on the map
    std::optional<NodeId> nodeUnderMouse() const;  // W2  grid: the open cell under the mouse;
                                                   // W3  road map: the nearest road point
    void paintStroke(std::pair<int, int> to);      // W2  paints from the last drag position to `to`
    void endStroke();                              // W4  a drag ended: its changes become one undo step
    void mapEdited();                              // W4  after an undo / redo: rebuild the graph, restart
    void placeGridMarkers();                       // W3  start / goal in the grid's corners, no stops
    void resetSearch();                            // W3  drops pf_ and the result: call BEFORE a graph changes
    void setSource(MapSource s);                   // W3  grid or campus walk / drive; markers to defaults
    bool loadRoadMap(const std::string& path, TravelMode mode);   // W3  false if the file can't be loaded
    const Graph& activeGraph() const;              // W3  the road graph if one is loaded, else graph_
    float heuristicScale() const;                  // W3  1 on the grid, E's scale on a road map
    Path shownRoute() const;                       // W3  for D's route stats
    std::vector<std::string> legLabels() const;    // W3  the panel's Legs list
    bool racing() const;                           // W4  race mode is on
    bool stepSearch();                             // W4  one step of the search (or every racer); false when done
    void drawRace(const Graph& g);                 // W4  one tile per racer and the dividers
    void drawRaceLabels();                         // W4  a label per tile (inside the ImGui frame)

    Map map_;                                      // W1
    GridGraph graph_{0, 0};                        // W1
    std::vector<std::unique_ptr<MapGenerator>> generators_;   // W2  Random walls, Cave, Maze
    MapGenerator* generator_ = nullptr;            // W1  the chosen one (W2: picked by name)
    Renderer renderer_;                            // W1
    UI ui_;                                        // W1
    UI::Settings settings_;                        // W1  the panel's choices from the last frame
    NodeId start_ = -1, goal_ = -1;                // W1  fixed corners in W1, clicks from W2
    std::vector<NodeId> stops_;                    // W2  shift-clicked stops, in click order
    TerrainBrush brush_;                           // W2  D's brush
    EditorPanel editor_;                           // W2  D's brush controls, shown in the panel
    std::optional<std::pair<int, int>> lastPaint_; // W2  where the current drag painted last
    EditHistory history_;                          // W4  D's undo / redo for painting (grid map only)
    std::optional<Map> strokeBefore_;              // W4  the map as it was when the current drag began
    bool undoClicked_ = false;                     // W4  set by D's Undo / Redo buttons, handled in update()
    std::unique_ptr<Problem> problem_;             // W2
    std::optional<ProblemResult> result_;          // W2  the last solve, until something changes
    std::string shownMode_ = "Shortest path";      // W2  the mode last frame, to notice a switch
    std::string message_;                          // W3  shown in the panel (e.g. too many stops); cleared with the result
    std::optional<RoadMap> roadMap_;               // W3  the campus map, while a road source is shown
    MapSource source_ = MapSource::Grid;           // W3  the source currently shown
    bool gridMapLoaded_ = false;                   // W3  set by D's Load button, handled in update()
    bool markersMoved_ = false;                    // W3  set by D's place picker, handled in update()
    std::unique_ptr<Pathfinder> pf_;               // W1
    RaceView race_;                                // W4  race mode's searches (pf_ is unused while racing)
    bool searchDone_ = false;                      // W1  step() returned false
    float stepBudget_ = 0.0f;                      // W1  steps owed at the chosen speed (time accumulator)
    float appliedWeight_ = 1.0f;                   // W2  the weight the current search was started with
    unsigned seed_ = 2;                            // W1  each new map uses the next seed
    int windowW_ = kStartW, windowH_ = kStartH;     // W3  last window size seen, to spot a resize
};

}
