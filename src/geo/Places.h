#pragma once
#include "RoadGraphBuilder.h"
#include <string>
#include <vector>

namespace pf {

// One line of turn-by-turn directions: a run of edges on the same street
struct DirectionStep {                                              // W4 (stretch)
    std::string street;                                             // from RoadMap::streetOf, e.g. "Footpath"
    double meters = 0;                                              // this stretch's length, from real positions
};

struct RouteStats {                                                 // W3
    double meters = 0;                                              // from real positions (coords)
    double seconds = 0;                                             // from edge weights
    std::vector<std::string> streets;                               // in order, repeats in a row merged
    std::vector<DirectionStep> steps;                               // W4  same street in a row = one step;
                                                                    //     their meters add up to meters
};

class Places {
public:
    // The road point closest to a position in the map's meters. The map must not be empty.
    NodeId nearestNode(const RoadMap& m, float x, float y) const;   // W2
    // Snaps a real position to the nearest road node (by lat / lon) and stores it in m.places.
    // The same name again replaces it. The map must not be empty.
    void add(RoadMap& m, const std::string& name, LatLon where) const;   // W3
    // Distance, time and streets along a path. An empty path gives 0 m, 0 s and no streets.
    // The mode isn't needed yet; it's there for turn-by-turn directions (week 4 stretch).
    RouteStats describe(const RoadMap& m, const Path& p, TravelMode mode) const;   // W3
};

}
