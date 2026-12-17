// Owner: A. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "core/Factory.h"
#include "core/FindPath.h"
#include "core/Graph.h"
#include "core/MinHeap.h"

#include <cassert>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace pf {
void contractsA() {
    // W1: a duplicate edge keeps the cheaper weight; a zero weight is ignored
    {
        Graph g;
        g.addNode();
        g.addNode();
        g.addEdge(0, 1, 4);
        g.addEdge(0, 1, 2);
        g.addEdge(1, 0, 0);
        assert(g.neighbors(0).size() == 1 && g.neighbors(0)[0].weight == 2);
        assert(g.neighbors(1).empty());
    }

    // W1: id(x, y) and cell(id) round-trip for every cell
    {
        GridGraph grid(5, 4);
        for (int y = 0; y < 4; ++y)
            for (int x = 0; x < 5; ++x)
                assert((grid.cell(grid.id(x, y)) == std::pair<int, int>{x, y}));
    }

    // W1: the search promises, checked for every name in PathfinderFactory::names()
    // Graph: 0 - 1 - 2 (two-way), and node 3 cut off
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addTwoWayEdge(0, 1, 1);
    g.addTwoWayEdge(1, 2, 1);

    for (const std::string& name : PathfinderFactory::names()) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        assert(pf);                                          // every name can be created

        Path p = findPath(*pf, g, 0, 2);                     // starts at start, ends at goal
        assert(!p.empty() && p.front() == 0 && p.back() == 2);
        assert(pf->stats().pathLength == static_cast<int>(p.size()) - 1);

        assert(findPath(*pf, g, 0, 3).empty());              // unreachable goal: empty path
        assert(pf->stats().pathCost == 0);

        assert((findPath(*pf, g, 1, 1) == Path{1}));         // start = goal
        assert(pf->stats().pathLength == 0);
        assert(!pf->step());                                 // step() after finishing: false

        assert(findPath(*pf, g, -1, 2).empty());             // invalid start: empty, no crash
        assert(findPath(*pf, g, 0, -1).empty());             // invalid goal: empty, no crash
    }

    // W2: A* with weight 0 gives the same cost and expansions as Dijkstra
    {
        GridGraph grid(6, 5);                                // open grid, costs 1, 2 or 3 to enter
        auto cost = [](int x, int y) { return Cost(1 + (x * 2 + y) % 3); };
        for (int y = 0; y < 5; ++y)
            for (int x = 0; x < 6; ++x) {
                if (x > 0) grid.addEdge(grid.id(x - 1, y), grid.id(x, y), cost(x, y));
                if (x < 5) grid.addEdge(grid.id(x + 1, y), grid.id(x, y), cost(x, y));
                if (y > 0) grid.addEdge(grid.id(x, y - 1), grid.id(x, y), cost(x, y));
                if (y < 4) grid.addEdge(grid.id(x, y + 1), grid.id(x, y), cost(x, y));
            }
        std::unique_ptr<Pathfinder> dijkstra = PathfinderFactory::create("Dijkstra");
        std::unique_ptr<Pathfinder> astar = PathfinderFactory::create("A*");
        astar->setWeight(0);
        findPath(*dijkstra, grid, grid.id(0, 2), grid.id(4, 3));
        findPath(*astar, grid, grid.id(0, 2), grid.id(4, 3));
        assert(astar->stats().pathCost == dijkstra->stats().pathCost);
        assert(astar->stats().nodesExpanded == dijkstra->stats().nodesExpanded);
    }

    // W3: Factory<Base>: nullptr for an unknown name, adding a name again replaces it, names() sorted
    {
        Factory<Pathfinder> f;
        f.add("Dijkstra", [] { return std::make_unique<Dijkstra>(); });
        f.add("BFS", [] { return std::make_unique<Dijkstra>(); });
        f.add("BFS", [] { return std::make_unique<BFS>(); });
        assert(f.create("Unknown") == nullptr);
        assert(f.create("BFS")->name() == "BFS");
        assert((f.names() == std::vector<std::string>{"BFS", "Dijkstra"}));
    }

    // W3: a blocked edge leaves neighbors() but shows in blockedEdges(); blocking twice or a
    // missing edge does nothing; unblocking brings back the old route cost
    {
        Graph g;
        for (int i = 0; i < 3; ++i) g.addNode();
        g.addTwoWayEdge(0, 1, 1);
        g.addTwoWayEdge(1, 2, 1);
        g.addTwoWayEdge(0, 2, 5);
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create("Dijkstra");
        findPath(*pf, g, 0, 2);
        const Cost before = pf->stats().pathCost;

        g.setEdgeBlocked(1, 2, true);
        g.setEdgeBlocked(1, 2, true);
        g.setEdgeBlocked(2, 2, true);
        assert(g.isEdgeBlocked(1, 2) && !g.isEdgeBlocked(2, 1) && !g.isEdgeBlocked(2, 2));
        assert(g.blockedEdges().size() == 1);
        for (const Edge& e : g.neighbors(1)) assert(e.to != 2);
        findPath(*pf, g, 0, 2);
        assert(pf->stats().pathCost == 5);

        g.setEdgeBlocked(1, 2, false);
        findPath(*pf, g, 0, 2);
        assert(pf->stats().pathCost == before && g.blockedEdges().empty());
    }

    // W3: MinHeap: the smallest item by Compare is on top, with the default std::less
    {
        MinHeap<int> h;
        for (int v : {5, 2, 8, 2}) h.push(v);
        assert(h.top() == 2 && h.size() == 4);
        h.pop();
        assert(h.top() == 2);
        h.pop();
        assert(h.top() == 5);
    }

    // W3: setHeuristicScale only changes A* and Greedy; with 1 / top speed on time weights,
    // A* still matches Dijkstra's cost
    {
        // Positions in meters, weights in seconds. Straight to the goal is a slow road (2 m/s);
        // the detour through node 3 is fast (10 m/s, the top speed). Without the scale, the
        // heuristic overestimates and A* takes the slow road.
        Graph g;
        g.addNode(0, 0);
        g.addNode(100, 0);
        g.addNode(200, 0);
        g.addNode(100, 100);
        const Cost diagonal = std::hypot(100.0f, 100.0f);
        g.addTwoWayEdge(0, 1, 100.0f / 2.0f);
        g.addTwoWayEdge(1, 2, 100.0f / 2.0f);
        g.addTwoWayEdge(0, 3, diagonal / 10.0f);
        g.addTwoWayEdge(3, 2, diagonal / 10.0f);
        std::unique_ptr<Pathfinder> dijkstra = PathfinderFactory::create("Dijkstra");
        std::unique_ptr<Pathfinder> astar = PathfinderFactory::create("A*");
        astar->setHeuristicScale(1.0f / 10.0f);
        findPath(*dijkstra, g, 0, 2);
        findPath(*astar, g, 0, 2);
        assert((dijkstra->path() == Path{0, 3, 2}));
        assert(std::abs(astar->stats().pathCost - dijkstra->stats().pathCost) < 1e-3f);
        for (const std::string& name : PathfinderFactory::names()) {
            std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
            pf->setHeuristicScale(0.5f);                     // every algorithm accepts it
            assert(!findPath(*pf, g, 0, 2).empty());
        }
    }

    // W4 (stretch): Bidirectional costs the same as Dijkstra, ignores weight and scale, and
    // follows one-way edges the right way round when it searches back from the goal.
    // One-way graph: s=0 -> 1 -> 4=t costs 10 in 2 edges (where the two sides meet first);
    // 0 -> 2 -> 3 -> 5 -> 4 costs 8 in 4 edges (the cheapest); 4 -> 0 costs 1 but goes the
    // wrong way, so a backward search over outgoing edges would take it.
    {
        Graph g;
        for (int i = 0; i < 6; ++i) g.addNode();
        g.addEdge(0, 1, 5);
        g.addEdge(1, 4, 5);
        g.addEdge(0, 2, 2);
        g.addEdge(2, 3, 2);
        g.addEdge(3, 5, 2);
        g.addEdge(5, 4, 2);
        g.addEdge(4, 0, 1);
        std::unique_ptr<Pathfinder> both = PathfinderFactory::create("Bidirectional");
        assert(both);
        both->setWeight(5);                                  // both do nothing
        both->setHeuristicScale(3);
        assert((findPath(*both, g, 0, 4) == Path{0, 2, 3, 5, 4}));
        assert(both->stats().pathCost == 8 && both->stats().pathLength == 4);
        assert((findPath(*both, g, 4, 1) == Path{4, 0, 1}));   // the other way only via 4 -> 0
        assert(both->stats().pathCost == 6);
        assert(!findPath(*both, g, 1, 2).empty());           // 1 -> 4 -> 0 -> 2
        g.setEdgeBlocked(4, 0, true);                        // blocked edges are left out too
        assert(findPath(*both, g, 4, 1).empty());
    }
}
}
