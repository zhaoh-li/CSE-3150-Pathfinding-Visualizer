// Owner: E. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "geo/Places.h"
#include "geo/RoadGraphBuilder.h"

#include <cassert>

namespace pf {
void contractsE() {
    // W2, on a small map: a triangle of roads plus a separate road that must be dropped
    RoadGraphBuilder b;
    b.addRoad({{1, {41.800, -72.250}}, {2, {41.801, -72.250}}, {3, {41.801, -72.249}}});
    b.addRoad({{3, {41.801, -72.249}}, {1, {41.800, -72.250}}});
    b.addRoad({{9, {41.900, -72.100}}, {8, {41.901, -72.100}}});
    RoadMap m = b.build();
    const int n = m.graph.nodeCount();
    assert(n == 3);                                          // only the largest piece, IDs 0 .. 2

    // Every edge weight is positive
    for (NodeId id = 0; id < n; ++id)
        for (const Edge& e : m.graph.neighbors(id)) assert(e.weight > 0);

    // Every node can reach every other node
    for (NodeId from = 0; from < n; ++from)
        for (NodeId to = 0; to < n; ++to) {
            BFS bfs;
            assert(!findPath(bfs, m.graph, from, to).empty());
        }

    // nearestNode on a node's own position returns that node
    Places places;
    for (NodeId id = 0; id < n; ++id)
        assert(places.nearestNode(m, m.graph.node(id).x, m.graph.node(id).y) == id);
}
}
