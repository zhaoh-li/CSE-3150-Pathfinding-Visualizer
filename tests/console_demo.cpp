// console_demo (A + D, then everyone adds to it): runs the project in the console, with no
// graphics. Generates a map, runs every algorithm on it, then a waypoint route and a tour.
// Usage: console_demo [seed] [width] [height]      (default: 42 30 15)
// The app's first map is seed 2 at 60 x 45, so `console_demo 2 60 45` gives numbers to compare.
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "gen/Generator.h"
#include "problems/Problem.h"
#include "problems/Tour.h"

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <vector>

using namespace pf;

namespace {

// '#' wall, '.' grass, 'm' mud, 'w' water
char symbol(Terrain t) {
    switch (t) {
        case Terrain::Wall:  return '#';
        case Terrain::Mud:   return 'm';
        case Terrain::Water: return 'w';
        default:             return '.';
    }
}

// The map as text, with routes drawn as '*', stops as 1, 2, 3 and the start / goal as S / G
void printMap(const Map& map, const GridGraph& graph, const std::vector<Path>& routes,
              const std::vector<NodeId>& stops, NodeId start, NodeId goal) {
    std::vector<std::string> rows(map.height(), std::string(map.width(), ' '));
    for (int y = 0; y < map.height(); ++y)
        for (int x = 0; x < map.width(); ++x) rows[y][x] = symbol(map.at(x, y));
    auto put = [&](NodeId id, char c) {
        auto [x, y] = graph.cell(id);
        rows[y][x] = c;
    };
    for (const Path& route : routes)
        for (NodeId id : route) put(id, '*');
    for (std::size_t i = 0; i < stops.size(); ++i) put(stops[i], static_cast<char>('1' + i));
    put(start, 'S');
    if (goal >= 0) put(goal, 'G');
    for (const std::string& row : rows) std::cout << "  " << row << '\n';
}

// Every node the start can reach (a plain flood over the graph's edges)
std::vector<bool> reachableFrom(const Graph& g, NodeId start) {
    std::vector<bool> seen(g.nodeCount(), false);
    std::queue<NodeId> q;
    q.push(start);
    seen[start] = true;
    while (!q.empty()) {
        const NodeId cur = q.front();
        q.pop();
        for (const Edge& e : g.neighbors(cur))
            if (!seen[e.to]) { seen[e.to] = true; q.push(e.to); }
    }
    return seen;
}

// The reachable cell nearest (x, y)
NodeId nearestReachable(const GridGraph& g, const std::vector<bool>& reachable, int x, int y) {
    NodeId best = -1;
    int bestDist = 0;
    for (NodeId id = 0; id < g.nodeCount(); ++id) {
        if (!reachable[id]) continue;
        auto [cx, cy] = g.cell(id);
        const int d = (cx - x) * (cx - x) + (cy - y) * (cy - y);
        if (best < 0 || d < bestDist) { best = id; bestDist = d; }
    }
    return best;
}

void printResult(const char* title, const ProblemResult& r) {
    if (r.legs.empty()) {
        std::printf("%s: no route\n", title);
        return;
    }
    int length = 0;
    for (const Path& leg : r.legs) length += static_cast<int>(leg.size()) - 1;
    std::printf("%s: %zu legs, cost %.0f, length %d steps, time %.0f us\n", title, r.legs.size(),
                static_cast<double>(r.totalCost), length, r.micros);
}

}  // namespace

int main(int argc, char** argv) {
    unsigned seed = argc > 1 ? static_cast<unsigned>(std::strtoul(argv[1], nullptr, 10)) : 42u;
    const int width = argc > 2 ? std::atoi(argv[2]) : 30;
    const int height = argc > 3 ? std::atoi(argv[3]) : 15;
    if (width < 5 || height < 5) {
        std::cerr << "width and height must be at least 5\n";
        return 1;
    }

    // Random walls can cut the goal off completely. For a useful demo, try the next
    // seed until Dijkstra finds a route (BFS and Dijkstra always agree on whether one exists).
    RandomWallGenerator generator;
    Map map;
    GridGraph graph(0, 0);
    NodeId start = -1, goal = -1;
    const unsigned askedSeed = seed;
    for (int tries = 0; tries < 100; ++tries, ++seed) {
        map = generator.generate(width, height, seed);
        map.set(1, 1, Terrain::Grass);                   // start and goal in the inside corners, open
        map.set(width - 2, height - 2, Terrain::Grass);
        graph = map.toGraph();
        start = graph.id(1, 1);
        goal = graph.id(width - 2, height - 2);
        Dijkstra probe;
        if (!findPath(probe, graph, start, goal).empty()) break;
    }

    std::cout << generator.name() << " map, " << width << " x " << height << ", seed " << seed;
    if (seed == askedSeed + 1) std::cout << " (seed " << askedSeed << " had no route)";
    else if (seed != askedSeed) std::cout << " (seeds " << askedSeed << "-" << seed - 1 << " had no route)";
    std::cout << "\nStart S = (1, 1), goal G = (" << width - 2 << ", " << height - 2 << ")\n\n";

    // ---- Every algorithm, start to goal ----
    std::printf("  %-13s %6s %8s %9s %10s\n", "Algorithm", "Cost", "Length", "Expanded", "Time (us)");
    Path dijkstraPath;
    for (const std::string& name : PathfinderFactory::names()) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        const Path path = findPath(*pf, graph, start, goal);
        const RunStats& s = pf->stats();
        if (path.empty())
            std::printf("  %-13s %6s\n", name.c_str(), "-");
        else
            std::printf("  %-13s %6.0f %8d %9d %10.0f\n", name.c_str(), static_cast<double>(s.pathCost),
                        s.pathLength, s.nodesExpanded, s.micros);
        if (name == "Dijkstra") dijkstraPath = path;
    }
    std::cout << "\nDijkstra's path:\n";
    printMap(map, graph, {dijkstraPath}, {}, start, goal);

    // ---- Waypoints and a tour, through 3 stops the start can reach ----
    const std::vector<bool> reachable = reachableFrom(graph, start);
    const std::vector<NodeId> stops = {nearestReachable(graph, reachable, width - 2, 1),
                                       nearestReachable(graph, reachable, width / 2, height / 2),
                                       nearestReachable(graph, reachable, 1, height - 2)};

    WaypointProblem waypoints;
    waypoints.setPathfinder(std::make_unique<Dijkstra>());
    std::vector<NodeId> visit{start};
    visit.insert(visit.end(), stops.begin(), stops.end());
    visit.push_back(goal);
    waypoints.setStops(visit);
    const ProblemResult w = waypoints.solve(graph);
    std::cout << '\n';
    printResult("Waypoints S -> 1 -> 2 -> 3 -> G (Dijkstra)", w);
    printMap(map, graph, w.legs, stops, start, goal);

    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setPathfinder(std::make_unique<Dijkstra>());
    std::vector<NodeId> tourStops{start};
    tourStops.insert(tourStops.end(), stops.begin(), stops.end());
    tour.setStops(tourStops);
    const ProblemResult t = tour.solve(graph);
    std::cout << '\n';
    printResult("Exact tour from S through 1, 2, 3 and back (Dijkstra)", t);
    std::cout << "  visiting order: S";
    for (std::size_t i = 1; i < t.stopOrder.size(); ++i)
        for (std::size_t k = 0; k < stops.size(); ++k)
            if (t.stopOrder[i] == stops[k]) std::cout << " -> " << k + 1;
    std::cout << " -> S   (" << tour.ordersTried() << " orders tried)\n";
    printMap(map, graph, t.legs, stops, start, -1);
    return 0;
}
