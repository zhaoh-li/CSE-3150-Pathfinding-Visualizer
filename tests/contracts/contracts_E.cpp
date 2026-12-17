// Owner: E. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "geo/Places.h"
#include "geo/RoadGraphBuilder.h"
#include "io/MapIO.h"

#include <cassert>
#include <string>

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

    // W3: driving: one-way roads only go forward, footpaths are left out, and every kept node can
    // reach every other; walking ignores one-way. Weights are seconds (meters / speed).
    {
        RoadGraphBuilder drive(TravelMode::Drive), walk(TravelMode::Walk);
        for (RoadGraphBuilder* rb : {&drive, &walk}) {
            rb->addRoad({{1, {41.800, -72.250}}, {2, {41.801, -72.250}}, {3, {41.801, -72.249}}, {1, {41.800, -72.250}}},
                        true, "residential", "Loop");
            rb->addRoad({{3, {41.801, -72.249}}, {4, {41.802, -72.249}}}, false, "footway", "");
        }
        RoadMap d = drive.build(), w = walk.build();
        assert(d.graph.nodeCount() == 3 && w.graph.nodeCount() == 4);
        for (NodeId id = 0; id < 3; ++id) {
            assert(d.graph.neighbors(id).size() == 1);           // one-way: only the forward edge
            for (const Edge& e : d.graph.neighbors(id)) assert(e.weight > 0);
        }
        assert(w.graph.neighbors(*walk.nodeOf(1)).size() == 2);  // walking: both directions
        for (NodeId from = 0; from < 3; ++from)
            for (NodeId to = 0; to < 3; ++to) {
                BFS bfs;
                assert(!findPath(bfs, d.graph, from, to).empty());
            }
        assert(d.heuristicScale < w.heuristicScale);             // driving is faster

        // A one-way dead end (node 6) can be reached but can't get back, so driving drops it
        RoadGraphBuilder dead(TravelMode::Drive);
        dead.addRoad({{1, {41.800, -72.250}}, {2, {41.801, -72.250}}}, false, "residential", "");
        dead.addRoad({{2, {41.801, -72.250}}, {6, {41.802, -72.250}}}, true, "residential", "");
        assert(dead.build().graph.nodeCount() == 2 && !dead.nodeOf(6));
    }

    // W3: coords has one entry per node, and a place maps to a node in the graph
    {
        RoadGraphBuilder rb;
        rb.addRoad({{1, {41.800, -72.250}}, {2, {41.801, -72.250}}});
        RoadMap r = rb.build();
        assert(static_cast<int>(r.coords.size()) == r.graph.nodeCount());
        Places p;
        p.add(r, "Somewhere", {41.8009, -72.2501});
        assert(r.places.at("Somewhere") == *rb.nodeOf(2));
    }

    // W3: describe gives meters, seconds and streets in order; an empty path gives zeros
    {
        RoadGraphBuilder rb;
        rb.addRoad({{1, {41.800, -72.250}}, {2, {41.801, -72.250}}}, false, "residential", "A Street");
        rb.addRoad({{2, {41.801, -72.250}}, {3, {41.802, -72.250}}}, false, "service", "");
        RoadMap r = rb.build();
        for (const auto& entry : r.streetOf)
            assert(entry.first.first < r.graph.nodeCount() && entry.first.second < r.graph.nodeCount());
        Places p;
        RouteStats s = p.describe(r, {*rb.nodeOf(1), *rb.nodeOf(2), *rb.nodeOf(3)}, TravelMode::Walk);
        assert(s.meters > 222 && s.meters < 223 && s.seconds > 0);
        assert(s.streets.size() == 2 && s.streets[0] == "A Street");
        RouteStats empty = p.describe(r, {}, TravelMode::Walk);
        assert(empty.meters == 0 && empty.seconds == 0 && empty.streets.empty());
        // W4 (stretch): one step per street in a row, adding up to the whole distance
        assert(s.steps.size() == 2 && s.steps[0].street == "A Street" && s.steps[1].street == s.streets[1]);
        assert(s.steps[0].meters + s.steps[1].meters > s.meters - 0.01 && s.steps[0].meters + s.steps[1].meters < s.meters + 0.01);
        assert(empty.steps.empty());
    }

    // W3: saving then loading gives the same map; a missing file gives nothing
    {
        Map m(4, 3);
        m.set(0, 0, Terrain::Wall);
        m.set(1, 1, Terrain::Mud);
        m.set(3, 2, Terrain::Water);
        const std::string path = std::string(PF_TEST_TMP) + "/contracts_map.txt";
        assert(MapIO::save(m, path));
        std::optional<Map> back = MapIO::load(path);
        assert(back && back->width() == 4 && back->height() == 3);
        for (int y = 0; y < 3; ++y)
            for (int x = 0; x < 4; ++x) assert(back->at(x, y) == m.at(x, y));
        assert(!MapIO::load(std::string(PF_TEST_TMP) + "/no_such_map.txt"));
    }
}
}
