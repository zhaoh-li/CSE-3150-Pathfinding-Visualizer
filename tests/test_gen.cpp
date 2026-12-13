#include "contracts/Contracts.h"
#include "gen/Generator.h"
#include "editor/Benchmark.h"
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
    std::cout << "All map and brush tests passed.\n";
}
