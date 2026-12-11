// console_demo (A + D, then everyone adds to it): runs the project in the console,
// with no graphics. Week 1: generate a map, run Dijkstra on it, print the result.
// Usage: console_demo [seed]
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "gen/Generator.h"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace pf;

// '#' wall, '.' grass, 'm' mud, 'w' water, '*' path, 'S' start, 'G' goal
static char symbol(Terrain t) {
    switch (t) {
        case Terrain::Wall:  return '#';
        case Terrain::Mud:   return 'm';
        case Terrain::Water: return 'w';
        default:             return '.';
    }
}

int main(int argc, char** argv) {
    const int width = 30, height = 15;
    unsigned seed = argc > 1 ? static_cast<unsigned>(std::strtoul(argv[1], nullptr, 10)) : 42u;

    // Random walls can cut the goal off completely. For a useful demo, try the next
    // seed until Dijkstra finds a route (BFS and Dijkstra always agree on whether one exists).
    RandomWallGenerator generator;
    Map map;
    GridGraph graph(0, 0);
    NodeId start = -1, goal = -1;
    for (int tries = 0; tries < 100; ++tries, ++seed) {
        map = generator.generate(width, height, seed);
        map.set(1, 1, Terrain::Grass);                   // make sure start and goal are open
        map.set(width - 2, height - 2, Terrain::Grass);
        graph = map.toGraph();
        start = graph.id(1, 1);
        goal = graph.id(width - 2, height - 2);
        Dijkstra probe;
        if (!findPath(probe, graph, start, goal).empty()) break;
    }

    std::cout << generator.name() << " map, " << width << " x " << height << ", seed " << seed << "\n\n";

    for (const std::string& name : PathfinderFactory::names()) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        Path path = findPath(*pf, graph, start, goal);

        std::vector<std::string> rows(height, std::string(width, ' '));
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x) rows[y][x] = symbol(map.at(x, y));
        for (NodeId id : path) {
            auto [x, y] = graph.cell(id);
            rows[y][x] = '*';
        }
        rows[1][1] = 'S';
        rows[height - 2][width - 2] = 'G';

        std::cout << name << ":\n";
        for (const std::string& row : rows) std::cout << "  " << row << '\n';
        if (path.empty()) {
            std::cout << "  no route\n\n";
        } else {
            const RunStats& stats = pf->stats();
            std::cout << "  cost " << stats.pathCost << ", length " << stats.pathLength
                      << " steps, nodes expanded " << stats.nodesExpanded << "\n\n";
        }
    }
    return 0;
}
