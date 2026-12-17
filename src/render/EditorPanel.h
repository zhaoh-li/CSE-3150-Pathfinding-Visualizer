#pragma once
#include "editor/EditHistory.h"   // W4
#include "editor/TerrainBrush.h"
#include "editor/RoadEditor.h"     // W3
#include "geo/Places.h"            // W3
#include "io/MapIO.h"              // W3
#include "raylib.h"                // W3  Vector2
#include <string>                  // W3

namespace pf {

// D's map tools. C's App owns one and calls it every frame. Each bool says whether something
// changed, so the App knows to restart its search.
class EditorPanel {
public:
    void drawBrushControls(TerrainBrush& brush);                                   // W2  terrain type + radius
    bool drawFileButtons(Map& m);                                                  // W3  grid maps only
    bool drawPlacePicker(const RoadMap& m, NodeId& start, NodeId& goal);           // W3  From / To lists
    void drawRouteStats(const RoadMap& m, const Path& p, TravelMode mode) const;   // W3  uses Places::describe
                                                                                   // W4  + E's turn-by-turn steps
    bool drawUndoButtons(EditHistory& h, Map& m);                                  // W4  true if the map changed
    // Toggles the road nearest a click (in the road map's x / y meters). The App must drop its
    // search before calling this, because the graph changes.
    bool handleRoadClick(RoadMap& m, Vector2 world);                               // W3
private:
    int terrainIndex_ = 3;
    int radius_ = 0;
    Places places_;                                                                // W3
    RoadEditor roads_;                                                             // W3
    char fileName_[256] = "data/map.txt";                                          // W3  ImGui edits it in place
    std::string fileMessage_;                                                      // W3  "Saved", "Loaded", ...
};

}
