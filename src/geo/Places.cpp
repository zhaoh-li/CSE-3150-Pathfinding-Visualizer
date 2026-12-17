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

RouteStats Places::describe(const RoadMap& m, const Path& p, TravelMode /*mode*/) const {
    RouteStats stats;
    for (std::size_t i = 1; i < p.size(); ++i) {
        const NodeId a = p[i - 1], b = p[i];
        const double meters = RoadGraphBuilder::haversine(m.coords[a], m.coords[b]);
        stats.meters += meters;
        for (const Edge& e : m.graph.neighbors(a))
            if (e.to == b) { stats.seconds += e.weight; break; }
        const auto street = m.streetOf.find({a, b});
        if (street != m.streetOf.end() && (stats.streets.empty() || stats.streets.back() != street->second))
            stats.streets.push_back(street->second);

        // W4 turn-by-turn: the same street as the last step makes that step longer; a new street
        // starts a new step. An edge with no name stays in the current step, so the steps always
        // add up to the whole distance.
        if (street != m.streetOf.end() && (stats.steps.empty() || stats.steps.back().street != street->second))
            stats.steps.push_back(DirectionStep{street->second, 0});
        else if (stats.steps.empty())
            stats.steps.push_back(DirectionStep{"Unnamed road", 0});
        stats.steps.back().meters += meters;
    }
    return stats;
}

}
