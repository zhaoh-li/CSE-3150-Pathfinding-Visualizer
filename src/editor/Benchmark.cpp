#include "Benchmark.h"

#include "core/Algorithm.h"
#include "core/FindPath.h"
#include <cassert>
#include <cstdio>

namespace pf {

std::vector<BenchmarkRow> Benchmark::run(MapGenerator& gen, int mapCount, int size) {
    assert(mapCount > 0 && size >= 3);
    const std::vector<std::string> names = PathfinderFactory::names();
    std::vector<BenchmarkRow> rows(names.size());
    std::vector<double> costSum(names.size(), 0);
    for (std::size_t a = 0; a < names.size(); ++a) rows[a].algorithm = names[a];

    for (int seed = 1; seed <= mapCount; ++seed) {
        // Every algorithm searches the same map, so the comparison is fair
        // Start and goal go in the inside corners, moved into the largest open area if a corner is
        // sealed off (common in caves), the same rule the App uses
        Map map = gen.generate(size, size, static_cast<unsigned>(seed));
        map.set(1, 1, Terrain::Grass);
        map.set(size - 2, size - 2, Terrain::Grass);
        const auto [sx, sy] = mainAreaCellNear(map, 1, 1);
        const auto [gx, gy] = mainAreaCellNear(map, size - 2, size - 2);
        const GridGraph graph = map.toGraph();
        const NodeId start = graph.id(sx, sy), goal = graph.id(gx, gy);

        for (std::size_t a = 0; a < names.size(); ++a) {
            std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(names[a]);
            Path path;
            rows[a].avgMicros += timeIt([&] { path = findPath(*pf, graph, start, goal); });
            rows[a].avgExpanded += pf->stats().nodesExpanded;
            // No route is a failure, not cost 0. So is a map whose open area is a single cell, where
            // start and goal end up on the same cell: there's no route to measure.
            if (!path.empty() && start != goal) {
                ++rows[a].successes;
                costSum[a] += pf->stats().pathCost;
            }
        }
    }
    for (std::size_t a = 0; a < names.size(); ++a) {
        rows[a].avgMicros /= mapCount;
        rows[a].avgExpanded /= mapCount;
        rows[a].avgCost = rows[a].successes > 0 ? costSum[a] / rows[a].successes : 0;
    }
    return rows;
}

void Benchmark::print(const std::vector<BenchmarkRow>& rows) {
    std::printf("| Algorithm | Avg time (us) | Avg nodes expanded | Avg cost | Routes found |\n");
    std::printf("| --- | ---: | ---: | ---: | ---: |\n");
    for (const BenchmarkRow& r : rows)
        std::printf("| %s | %.1f | %.1f | %.1f | %d |\n", r.algorithm.c_str(), r.avgMicros, r.avgExpanded,
                    r.avgCost, r.successes);
}

}
