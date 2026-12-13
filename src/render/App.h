#pragma once
#include "Renderer.h"
#include "UI.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Generator.h"
#include "gen/Map.h"
#include <memory>
#include <optional>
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
    std::optional<NodeId> openCellUnderMouse() const;   // W2  the clicked cell's node, if it's on the map
                                                        //     and not a wall

    Map map_;                                      // W1
    GridGraph graph_{0, 0};                        // W1
    std::unique_ptr<MapGenerator> generator_;      // W1
    Renderer renderer_;                            // W1
    UI ui_;                                        // W1
    UI::Settings settings_;                        // W1  the panel's choices from the last frame
    NodeId start_ = -1, goal_ = -1;                // W1  fixed corners in W1, clicks from W2
    std::vector<NodeId> stops_;                    // W2  shift-clicked stops, in click order
    std::unique_ptr<Pathfinder> pf_;               // W1
    bool searchDone_ = false;                      // W1  step() returned false
    float stepBudget_ = 0.0f;                      // W1  steps owed at the chosen speed (time accumulator)
    unsigned seed_ = 2;                            // W1  each new map uses the next seed (seed 1 walls
                                                   //     off the goal, a poor first map)
};

}
