// Owner: A. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "core/Factory.h"
#include "core/FindPath.h"
#include "core/Graph.h"
#include "core/MinHeap.h"

#include <cassert>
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
}
}
