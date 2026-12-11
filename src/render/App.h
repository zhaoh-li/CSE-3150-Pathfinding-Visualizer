#pragma once
#include "Renderer.h"
#include "core/Graph.h"
#include "gen/Generator.h"
#include "gen/Map.h"
#include <memory>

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

    Map map_;                                      // W1
    GridGraph graph_{0, 0};                        // W1
    std::unique_ptr<MapGenerator> generator_;      // W1
    Renderer renderer_;                            // W1
    NodeId start_ = -1, goal_ = -1;                // W1  fixed corners in W1, clicks from W2
    unsigned seed_ = 1;                            // W1  each new map uses the next seed
};

}
