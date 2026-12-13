#include "Contracts.h"
#include "gen/Generator.h"
#include "editor/TerrainBrush.h"
#include "editor/Benchmark.h"
#include <cassert>
#include <queue>
#include <vector>

namespace pf {
void contractsD() {
    Map empty;
    assert(empty.width() == 0 && empty.height() == 0);
    assert(empty.toGraph().nodeCount() == 0);
    Map m(3, 3);
    m.set(-1, 0, Terrain::Wall);
    m.set(3, 0, Terrain::Wall);
    assert(m.at(0, 0) == Terrain::Grass);
    m.set(1, 1, Terrain::Wall);
    m.set(1, 0, Terrain::Mud);
    GridGraph g = m.toGraph();
    assert(g.nodeCount() == 9 && g.neighbors(g.id(1, 1)).empty());
    bool foundMud = false;
    for (NodeId id = 0; id < g.nodeCount(); ++id) {
        for (const auto& e : g.neighbors(id)) {
            assert(e.to != g.id(1, 1));
            if (id == g.id(0, 0) && e.to == g.id(1, 0)) {
                assert(e.weight == 3);
                foundMud = true;
            }
        }
    }
    assert(foundMud);
    RandomWallGenerator random;
    CaveGenerator cave;
    MazeGenerator maze;
    MapGenerator* gens[] = {&random, &cave, &maze};
    for (auto gen : gens) {
        for (int w = 3; w <= 12; ++w) {
            for (int h = 3; h <= 12; ++h) {
                for (unsigned seed = 0; seed < 4; ++seed) {
                    Map a = gen->generate(w, h, seed), b = gen->generate(w, h, seed);
                    for (int y = 0; y < h; ++y)
                        for (int x = 0; x < w; ++x) {
                            assert(a.at(x, y) == b.at(x, y));
                            if (x == 0 || y == 0 || x == w - 1 || y == h - 1)
                                assert(a.at(x, y) == Terrain::Wall);
                        }
                    if (gen != &maze) continue;
                    auto graph = a.toGraph();
                    std::vector<bool> seen(graph.nodeCount(), false);
                    std::queue<NodeId> q;
                    q.push(graph.id(1, 1));
                    seen[q.front()] = true;
                    while (!q.empty()) {
                        auto id = q.front(); q.pop();
                        for (const auto& e : graph.neighbors(id))
                            if (!seen[e.to]) { seen[e.to] = true; q.push(e.to); }
                    }
                    for (int y = 0; y < h; ++y)
                        for (int x = 0; x < w; ++x)
                            if (a.at(x, y) != Terrain::Wall) assert(seen[graph.id(x, y)]);
                }
            }
        }
    }
    TerrainBrush brush;
    Map painted(7, 7);
    brush.setTerrain(Terrain::Water);
    brush.setRadius(2);
    brush.paint(painted, 3, 3);
    for (int y = 0; y < 7; ++y)
        for (int x = 0; x < 7; ++x) {
            int dx = x - 3, dy = y - 3;
            assert(painted.at(x, y) == (dx*dx + dy*dy <= 4 ? Terrain::Water : Terrain::Grass));
        }
    brush.setRadius(-1);
    brush.paint(painted, 0, 0);
    assert(painted.at(0, 0) == Terrain::Water && painted.at(0, 1) == Terrain::Grass);
    brush.setRadius(2);
    brush.paint(painted, 0, 0);
    assert(painted.at(0, 2) == Terrain::Water && painted.at(2, 2) == Terrain::Water); // (2,2) already painted

    // W3: Benchmark: a map where the goal can't be reached counts toward time and nodes expanded,
    // but not toward the cost; if every map fails, avgCost and successes are 0
    {
        class AllWalls : public MapGenerator {
        public:
            std::string name() const override { return "All walls"; }
            Map generate(int w, int h, unsigned) override { return Map(w, h, Terrain::Wall); }
        } walls;
        for (const BenchmarkRow& r : Benchmark().run(walls, 2, 7))
            assert(r.successes == 0 && r.avgCost == 0 && r.avgExpanded > 0);
        MazeGenerator mz;
        for (const BenchmarkRow& r : Benchmark().run(mz, 2, 9)) assert(r.successes == 2 && r.avgCost > 0);
    }
}
}
