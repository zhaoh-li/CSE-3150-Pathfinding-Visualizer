#pragma once
#include "RoadGraphBuilder.h"

namespace pf {

class Places {
public:
    // The road point closest to a position in the map's meters. The map must not be empty.
    NodeId nearestNode(const RoadMap& m, float x, float y) const;   // W2
};

}
