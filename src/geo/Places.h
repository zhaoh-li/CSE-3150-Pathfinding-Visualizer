#pragma once
#include "RoadGraphBuilder.h"
#include <string>
#include <vector>

namespace pf {

struct RouteStats {                                                 // W3
    double meters = 0;                                              // from real positions (coords)
    double seconds = 0;                                             // from edge weights
    std::vector<std::string> streets;                               // in order, repeats in a row merged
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
