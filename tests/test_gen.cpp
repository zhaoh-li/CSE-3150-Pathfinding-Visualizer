#include "contracts/Contracts.h"
#include "gen/Generator.h"
#include "editor/Benchmark.h"
#include "editor/EditHistory.h"
#include "editor/TerrainBrush.h"
#include "editor/RoadEditor.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "geo/OsmLoader.h"
#include <cmath>
#include <cassert>
#include <iostream>
#include <memory>

// A generator whose maps are all wall: only the two corners the benchmark opens are open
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
    assert(rows.size() == 6 && rows[0].algorithm == "A*");   // W4: + Bidirectional
    double dijkstraCost = 0;
    for (const pf::BenchmarkRow& r : rows) {
        assert(r.successes == 5 && r.avgCost > 0 && r.avgExpanded > 0 && r.avgMicros > 0);
        if (r.algorithm == "Dijkstra") dijkstraCost = r.avgCost;
    }
    for (const pf::BenchmarkRow& r : rows)
        if (r.algorithm == "A*" || r.algorithm == "BFS" || r.algorithm == "Bidirectional") assert(r.avgCost == dijkstraCost);   // all shortest

    // Only the two corners are open, as one-cell areas: the goal moves onto the start's cell, and
    // that counts as a failure, not as a route of cost 0
    WalledOff walls;
    for (const pf::BenchmarkRow& r : bench.run(walls, 3, 9)) assert(r.successes == 0 && r.avgCost == 0);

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

    // Caves: corners are often sealed off, so start and goal move into the main open area and
    // every map has a route (before this, only about 3 caves in 100 did)
    pf::CaveGenerator cave;
    for (const pf::BenchmarkRow& r : bench.run(cave, 20, 31)) assert(r.successes == 20);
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

// mainAreaCellNear: a corner already in the main area stays; a sealed one moves to the nearest
// main-area cell; mazes keep their corners; a map with no open cell returns the cell unchanged
static void testMainAreaCellNear() {
    pf::Map m(7, 7, pf::Terrain::Grass);
    for (int i = 0; i < 7; ++i) {                     // border walls
        m.set(i, 0, pf::Terrain::Wall); m.set(i, 6, pf::Terrain::Wall);
        m.set(0, i, pf::Terrain::Wall); m.set(6, i, pf::Terrain::Wall);
    }
    assert((pf::mainAreaCellNear(m, 1, 1) == std::pair<int, int>{1, 1}));
    m.set(2, 1, pf::Terrain::Wall);                   // seal (1, 1) off
    m.set(1, 2, pf::Terrain::Wall);
    assert((pf::mainAreaCellNear(m, 1, 1) == std::pair<int, int>{2, 2}));   // nearest open, diagonal
    m.set(2, 2, pf::Terrain::Mud);                    // any terrain but wall counts as open
    assert((pf::mainAreaCellNear(m, 1, 1) == std::pair<int, int>{2, 2}));
    assert((pf::mainAreaCellNear(pf::Map(5, 5, pf::Terrain::Wall), 1, 1) == std::pair<int, int>{1, 1}));

    pf::MazeGenerator maze;
    for (unsigned seed = 1; seed <= 20; ++seed) {
        const pf::Map mz = maze.generate(31, 31, seed);
        assert((pf::mainAreaCellNear(mz, 1, 1) == std::pair<int, int>{1, 1}));
        assert((pf::mainAreaCellNear(mz, 29, 29) == std::pair<int, int>{29, 29}));
    }
}

// W4 (stretch): undo / redo. A stroke is the difference between the map before and after it.
static bool sameMap(const pf::Map& a, const pf::Map& b) {
    if (a.width() != b.width() || a.height() != b.height()) return false;
    for (int y = 0; y < a.height(); ++y)
        for (int x = 0; x < a.width(); ++x)
            if (a.at(x, y) != b.at(x, y)) return false;
    return true;
}

static void testUndoRedo() {
    const pf::Map original = pf::RandomWallGenerator().generate(12, 9, 3);
    pf::Map m = original;
    pf::TerrainBrush brush;

    // fromDiff keeps exactly the changed cells, including the last row and column
    brush.setTerrain(pf::Terrain::Water);
    brush.setRadius(1);
    brush.paint(m, 5, 4);
    m.set(11, 8, pf::Terrain::Mud);                     // the bottom-right corner (a wall before)
    const pf::Map afterFirst = m;
    std::unique_ptr<pf::PaintCommand> first = pf::PaintCommand::fromDiff(original, m);
    assert(first);
    int changed = 0;
    for (int y = 0; y < 9; ++y)
        for (int x = 0; x < 12; ++x) changed += original.at(x, y) != m.at(x, y);
    assert(static_cast<int>(first->changes().size()) == changed && changed >= 2);
    assert(!pf::PaintCommand::fromDiff(m, m));          // nothing changed: no command
    assert(!pf::PaintCommand::fromDiff(m, pf::Map(3, 3)));   // different sizes: no command

    // undo then apply gives the map back, cell for cell
    first->undo(m);
    assert(sameMap(m, original));
    first->apply(m);
    assert(sameMap(m, afterFirst));

    // The history: push, undo, redo; a new push clears the redo list
    pf::EditHistory h;
    assert(!h.canUndo() && !h.canRedo() && !h.undo(m) && !h.redo(m));
    h.push(std::move(first));
    brush.setTerrain(pf::Terrain::Wall);
    brush.setRadius(0);
    const pf::Map beforeSecond = m;
    brush.paint(m, 2, 2);
    brush.paint(m, 3, 2);
    const pf::Map afterSecond = m;
    h.push(pf::PaintCommand::fromDiff(beforeSecond, m));
    h.push(nullptr);                                    // an empty stroke is ignored
    assert(h.undo(m) && sameMap(m, beforeSecond));
    assert(h.undo(m) && sameMap(m, original));
    assert(!h.undo(m) && h.canRedo());
    assert(h.redo(m) && sameMap(m, afterFirst));
    assert(h.redo(m) && sameMap(m, afterSecond) && !h.canRedo());
    assert(h.undo(m) && h.canRedo());
    m.set(7, 7, pf::Terrain::Mud);                      // a new edit after an undo...
    h.push(pf::PaintCommand::fromDiff(afterFirst, m));
    assert(!h.canRedo() && !h.redo(m));                 // ...means the undone one can't come back

    // At most kMaxSteps edits; the oldest are forgotten first
    pf::EditHistory capped;
    pf::Map c(3, 1);
    for (int i = 0; i < static_cast<int>(pf::EditHistory::kMaxSteps) + 5; ++i) {
        const pf::Map before = c;
        c.set(i % 3, 0, c.at(i % 3, 0) == pf::Terrain::Mud ? pf::Terrain::Grass : pf::Terrain::Mud);
        capped.push(pf::PaintCommand::fromDiff(before, c));
    }
    int undos = 0;
    while (capped.undo(c)) ++undos;
    assert(undos == static_cast<int>(pf::EditHistory::kMaxSteps));
    // The 5 oldest flips were dropped, so undoing everything leaves the map as it was after them
    pf::Map expected(3, 1);
    for (int i = 0; i < 5; ++i)
        expected.set(i % 3, 0, expected.at(i % 3, 0) == pf::Terrain::Mud ? pf::Terrain::Grass : pf::Terrain::Mud);
    assert(sameMap(c, expected));
    capped.clear();
    assert(!capped.canUndo() && !capped.canRedo());
    std::cout << "Undo / redo tests passed.\n";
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
    testMainAreaCellNear();
    testBenchmark();
    testRoadEditor();
    testUndoRedo();
    std::cout << "All map and brush tests passed.\n";
}
