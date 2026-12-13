#include "contracts/Contracts.h"
#include "gen/Generator.h"
#include "editor/Benchmark.h"
#include "editor/RoadEditor.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "geo/OsmLoader.h"
#include <cmath>
#include <cassert>
#include <iostream>

// A generator whose maps are all wall, so the goal (even once set to grass) is never reachable
class WalledOff : public pf::MapGenerator {
public:
    std::string name() const override { return "Walled off"; }
    pf::Map generate(int w, int h, unsigned) override { return pf::Map(w, h, pf::Terrain::Wall); }
};

// Benchmark: one row per algorithm; a walled-off goal counts as a failure, not as cost 0
static void testBenchmark() {
    pf::MazeGenerator maze;
    pf::Benchmark bench;
    const std::vector<pf::BenchmarkRow> rows = bench.run(maze, 5, 15);
    assert(rows.size() == 5 && rows[0].algorithm == "A*");
    double dijkstraCost = 0;
    for (const pf::BenchmarkRow& r : rows) {
        assert(r.successes == 5 && r.avgCost > 0 && r.avgExpanded > 0 && r.avgMicros > 0);
        if (r.algorithm == "Dijkstra") dijkstraCost = r.avgCost;
    }
    for (const pf::BenchmarkRow& r : rows)
        if (r.algorithm == "A*" || r.algorithm == "BFS") assert(r.avgCost == dijkstraCost);   // all shortest

    WalledOff walls;
    for (const pf::BenchmarkRow& r : bench.run(walls, 3, 9)) {
        assert(r.successes == 0 && r.avgCost == 0);
        assert(r.avgExpanded == 1);                  // the start is expanded, then the search stops
    }

    // Half the maps have a route (odd seeds: open grass, cost 8 from (1, 1) to (5, 5)), half don't.
    // The cost is averaged over the 2 successes only: 8, not 4.
    class EveryOther : public pf::MapGenerator {
    public:
        std::string name() const override { return "Every other"; }
        pf::Map generate(int w, int h, unsigned seed) override {
            return pf::Map(w, h, seed % 2 ? pf::Terrain::Grass : pf::Terrain::Wall);
        }
    } mixed;
    for (const pf::BenchmarkRow& r : bench.run(mixed, 4, 7)) {
        assert(r.successes == 2);
        if (r.algorithm != "DFS") assert(r.avgCost == 8);
    }
    pf::Benchmark::print(rows);
}

// RoadEditor: one-way and two-way roads, repeats, clicks on segments, and the campus map
static void testRoadEditor() {
    // 0 --- 1 two-way, 100 m long; 1 -> 2 one-way, going north 50 m
    pf::Graph g;
    g.addNode(0, 0);
    g.addNode(100, 0);
    g.addNode(100, -50);
    g.addTwoWayEdge(0, 1, 100);
    g.addEdge(1, 2, 50);
    pf::RoadEditor roads;

    roads.setRoadBlocked(g, 0, 1, true);              // two-way: both directions
    assert(g.isEdgeBlocked(0, 1) && g.isEdgeBlocked(1, 0));
    roads.setRoadBlocked(g, 0, 1, true);              // twice: nothing more
    assert(g.blockedEdges().size() == 2);
    roads.setRoadBlocked(g, 1, 0, false);             // unblocking from either end opens both
    assert(!g.isEdgeBlocked(0, 1) && !g.isEdgeBlocked(1, 0) && g.blockedEdges().empty());

    roads.setRoadBlocked(g, 1, 2, true);              // one-way: only that direction
    assert(g.isEdgeBlocked(1, 2) && g.blockedEdges().size() == 1 && g.neighbors(2).empty());
    roads.setRoadBlocked(g, 1, 2, false);
    assert(!g.isEdgeBlocked(1, 2) && g.blockedEdges().empty());

    // A click 4 m from the middle of the 100 m road: both ends are ~50 m away, but it counts
    auto hit = roads.roadAt(g, 50, 4, 10);
    assert(hit && ((hit->first == 0 && hit->second == 1) || (hit->first == 1 && hit->second == 0)));
    assert(!roads.roadAt(g, 50, 30, 10));             // too far from every road
    hit = roads.roadAt(g, 103, -25, 10);              // beside the one-way road
    assert(hit && hit->first == 1 && hit->second == 2);
    roads.setRoadBlocked(g, 1, 2, true);
    hit = roads.roadAt(g, 103, -25, 10);              // a blocked road can still be clicked
    assert(hit && hit->first == 1 && hit->second == 2 && g.isEdgeBlocked(1, 2));

    // The campus map: block a road in the middle of the Library -> dorm route. Dijkstra goes
    // around it at a higher cost, and unblocking brings back the old cost.
    std::optional<pf::RoadMap> campus = pf::OsmLoader::load("data/uconn_storrs_roads.json", pf::TravelMode::Walk);
    assert(campus);
    const pf::NodeId from = campus->places.at("Library"), to = campus->places.at("Dorm (South Campus)");
    pf::Dijkstra d;
    const pf::Path before = pf::findPath(d, campus->graph, from, to);
    const pf::Cost cost = d.stats().pathCost;
    const pf::NodeId a = before[before.size() / 2], b = before[before.size() / 2 + 1];
    const pf::Node& na = campus->graph.node(a);
    const pf::Node& nb = campus->graph.node(b);
    hit = roads.roadAt(campus->graph, (na.x + nb.x) / 2, (na.y + nb.y) / 2, 5);   // click its middle
    assert(hit && ((hit->first == a && hit->second == b) || (hit->first == b && hit->second == a)));
    roads.setRoadBlocked(campus->graph, hit->first, hit->second, true);
    const pf::Path around = pf::findPath(d, campus->graph, from, to);
    assert(!around.empty() && d.stats().pathCost > cost);
    for (std::size_t i = 1; i < around.size(); ++i)
        assert(!((around[i - 1] == a && around[i] == b) || (around[i - 1] == b && around[i] == a)));
    std::cout << "Blocking one road on the Library -> dorm walk: " << cost << " s -> " << d.stats().pathCost
              << " s" << std::endl;
    roads.setRoadBlocked(campus->graph, hit->first, hit->second, false);
    pf::findPath(d, campus->graph, from, to);
    assert(std::fabs(d.stats().pathCost - cost) < 1e-3f);
}

int main() {
    pf::contractsD();
    pf::RandomWallGenerator random;
    pf::CaveGenerator cave;
    pf::MazeGenerator maze;
    pf::MapGenerator* gens[] = {&random, &cave, &maze};
    for (auto gen : gens) {
        auto map = gen->generate(15, 11, 42);
        std::cout << gen->name() << '\n';
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x)
                std::cout << (map.at(x, y) == pf::Terrain::Wall ? '#' : '.');
            std::cout << '\n';
        }
    }
    testBenchmark();
    testRoadEditor();
    std::cout << "All map and brush tests passed.\n";
}
