#pragma once
#include "RoadGraphBuilder.h"
#include <string>

namespace pf {

class Places {
public:
    // The road point closest to a position in the map's meters. The map must not be empty.
    NodeId nearestNode(const RoadMap& m, float x, float y) const;   // W2
    // Snaps a real position to the nearest road node (by lat / lon) and stores it in m.places.
    // The same name again replaces it. The map must not be empty.
    void add(RoadMap& m, const std::string& name, LatLon where) const;   // W3
};

}
