#pragma once
#include "core/RunStats.h"
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace pf {

// What the left mouse button does on the map
enum class MouseTool { Start, Goal, Paint, BlockRoad };               // W2  W3: + BlockRoad (road maps only)

// Which map is shown: the generated grid, or the campus road map in a travel mode
enum class MapSource { Grid, RoadWalk, RoadDrive };                 // W3

// What the status line shows
enum class SearchStatus { Ready, Running, Paused, Found, NoRoute };   // W1

// The ImGui side panel (right edge). Returns what the user chose this frame.
class UI {
public:
    struct Settings {
        std::string algorithm = "Dijkstra";                        // W1  falls back to names()[0] if missing
        float speed  = 30.0f;                                      // W1  steps per second
        float weight = 1.0f;                                       // W2  A*'s weight, kept when the algorithm changes
        bool  newMap = false, reset = false, playing = false, stepOnce = false;   // W1
        MouseTool tool = MouseTool::Start;                         // W2
        bool  clearStops = false;                                  // W2  one-frame button
        std::string mapType = "Random Walls";                      // W2  a generator's name()
        std::string mode = "Shortest path";                        // W2  "Shortest path" or a problemFactory() name
        bool  solve = false;                                       // W2  one-frame: Solve in a problem mode
        MapSource source = MapSource::Grid;                        // W3
        // W4  race mode: the ticked algorithms, in the panel's order (at least 2)
        std::vector<std::string> racers{"A*", "Greedy"};
        int highlightLeg = -1;                                     // W3  the leg under the mouse in the Legs
                                                                   //     list, else the clicked one; -1 = none
    };
    // stats.nodesExpanded < 0 shows as "-" (problem modes don't report it)
    Settings draw(const RunStats& stats,
                  const std::vector<std::string>& algorithmNames,    // W1
                  const std::vector<std::string>& modeNames);        // W2  W3: + problemFactory().names()
    void setPlaying(bool playing) { settings_.playing = playing; }         // the app pauses when a search ends
    void setAlgorithm(const std::string& name) { settings_.algorithm = name; }   // shows the fallback, if used
    void setStatus(SearchStatus status) { status_ = status; }                    // set each frame before draw()
    // Extra controls drawn under the Paint tool (D's brush controls), set once by the app
    void setBrushSection(std::function<void()> section) { brushSection_ = std::move(section); }
    void setMapTypes(std::vector<std::string> names) { mapTypes_ = std::move(names); }   // set once
    // W3  D's tools, set once by the app: grid maps get the file buttons, road maps the place
    // picker (both in the Map section) and the route stats (in the Stats section)
    void setGridTools(std::function<void()> section) { gridTools_ = std::move(section); }
    void setRoadTools(std::function<void()> section) { roadTools_ = std::move(section); }
    void setRouteStats(std::function<void()> section) { routeStats_ = std::move(section); }
    void setMessage(std::string text) { message_ = std::move(text); }   // W3  shown above the stats; "" = none
    // W3  call once after rlImGuiSetup: brighter hint text, remembered as the scale-1 style
    static void setupStyle();
    // W3  text, spacing and buttons at this scale (from uiScale()); call between frames
    void applyScale(float scale);
    void setSource(MapSource s) { settings_.source = s; }                // W3  e.g. back to Grid if a load fails
    // W3  one line per leg of the shown result ("1: Start -> 1  (34 s)"), set each frame; empty = no list.
    //     A clicked leg stays highlighted until it's clicked again or the result is cleared.
    void setLegs(std::vector<std::string> labels);
    void clearLegSelection() { clickedLeg_ = -1; settings_.highlightLeg = -1; }
    // W4  race mode: one row per racer, set each frame; empty = not racing
    struct RaceRow {
        std::string name;
        RunStats stats;
        bool done = false;          // false: cost shows as "-"
        int place = 0;              // 1 = finished first; 0 = still running or no route
        bool cheapest = false;
    };
    void setRaceStats(std::vector<RaceRow> rows) { raceStats_ = std::move(rows); }
    void setRacers(std::vector<std::string> names) { settings_.racers = std::move(names); }   // shows the fallback
private:
    Settings settings_;      // what persists between frames; the one-frame flags are cleared each frame
    SearchStatus status_ = SearchStatus::Ready;
    std::function<void()> brushSection_;
    std::function<void()> gridTools_, roadTools_, routeStats_;
    std::vector<std::string> mapTypes_;
    std::string message_;
    std::vector<std::string> legs_;
    std::vector<RaceRow> raceStats_;   // W4
    int clickedLeg_ = -1;
    float scale_ = 1.0f;     // W3  sizes the code sets itself (buttons, color squares) use it too
};

}
