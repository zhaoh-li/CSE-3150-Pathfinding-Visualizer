#include "Places.h"

#include <cassert>
#include <limits>

namespace pf {

NodeId Places::nearestNode(const RoadMap& m, float x, float y) const {
    assert(m.graph.nodeCount() > 0);
    // Checking every node is fast enough for a campus (about 8,000 nodes)
    NodeId best = 0;
    float bestDist = std::numeric_limits<float>::infinity();
    for (NodeId id = 0; id < m.graph.nodeCount(); ++id) {
        const Node& n = m.graph.node(id);
        const float dx = n.x - x, dy = n.y - y;
        const float dist = dx * dx + dy * dy;           // squared is enough for comparing
        if (dist < bestDist) { bestDist = dist; best = id; }
    }
    return best;
}

void Places::add(RoadMap& m, const std::string& name, LatLon where) const {
    assert(!m.coords.empty());
    NodeId best = 0;
    Cost bestMeters = std::numeric_limits<Cost>::infinity();
    for (NodeId id = 0; id < static_cast<NodeId>(m.coords.size()); ++id) {
        const Cost meters = RoadGraphBuilder::haversine(m.coords[id], where);
        if (meters < bestMeters) { bestMeters = meters; best = id; }
    }
    m.places[name] = best;
}

}
