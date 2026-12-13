#pragma once
#include "core/Graph.h"
#include <optional>
#include <utility>

namespace pf {

// Blocks and unblocks roads on the real map
class RoadEditor {                                                   // W3
public:
    // The road nearest (x, y) within radius, measured to the segment. Finds blocked roads too.
    // Use g.isEdgeBlocked() to decide which way to toggle.
    std::optional<std::pair<NodeId, NodeId>> roadAt(const Graph& g, float x, float y, float radius) const;
    // Both directions if the road is two-way; repeating it does nothing
    void setRoadBlocked(Graph& g, NodeId a, NodeId b, bool blocked);
};

}
