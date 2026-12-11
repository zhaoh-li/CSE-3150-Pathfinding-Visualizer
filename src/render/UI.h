#pragma once
#include "core/RunStats.h"
#include <string>
#include <vector>

namespace pf {

// The ImGui side panel (right edge). Returns what the user chose this frame.
class UI {
public:
    struct Settings {
        std::string algorithm = "Dijkstra";                        // W1  falls back to names()[0] if missing
        float speed  = 30.0f;                                      // W1  steps per second
        bool  newMap = false, reset = false, playing = false, stepOnce = false;   // W1
    };
    Settings draw(const RunStats& stats,
                  const std::vector<std::string>& algorithmNames);   // W1
private:
    Settings settings_;      // what persists between frames; the one-frame flags are cleared each frame
};

}
