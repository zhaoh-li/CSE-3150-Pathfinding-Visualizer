#include "RoadEditor.h"

#include <algorithm>
#include <cmath>

namespace pf {

namespace {
// Distance from point p to the segment a-b: project p onto the line, clamp to the segment's
// ends, and measure to that spot. A click near the middle of a long road counts, even though
// both of its ends are far away.
float distanceToSegment(float px, float py, const Node& a, const Node& b) {
    const float dx = b.x - a.x, dy = b.y - a.y;
    const float lengthSquared = dx * dx + dy * dy;
    float t = 0;                                       // 0 = at a, 1 = at b
    if (lengthSquared > 0) t = std::clamp(((px - a.x) * dx + (py - a.y) * dy) / lengthSquared, 0.0f, 1.0f);
    return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}
}  // namespace

std::optional<std::pair<NodeId, NodeId>> RoadEditor::roadAt(const Graph& g, float x, float y, float radius) const {
    std::optional<std::pair<NodeId, NodeId>> best;
    float bestDistance = radius;
    auto consider = [&](NodeId from, NodeId to) {
        const float d = distanceToSegment(x, y, g.node(from), g.node(to));
        if (d <= bestDistance) { bestDistance = d; best = std::make_pair(from, to); }
    };
    for (NodeId id = 0; id < g.nodeCount(); ++id)
        for (const Edge& e : g.neighbors(id)) consider(id, e.to);
    for (const auto& [from, e] : g.blockedEdges()) consider(from, e.to);   // so they can be clicked again
    return best;
}

void RoadEditor::setRoadBlocked(Graph& g, NodeId a, NodeId b, bool blocked) {
    // Two-way if the reverse edge exists, open or already blocked
    bool twoWay = g.isEdgeBlocked(b, a);
    for (const Edge& e : g.neighbors(b)) twoWay = twoWay || e.to == a;
    g.setEdgeBlocked(a, b, blocked);                   // A's function ignores repeats
    if (twoWay) g.setEdgeBlocked(b, a, blocked);
}

}
