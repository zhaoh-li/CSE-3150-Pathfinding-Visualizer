// Owner: A. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include "core/Graph.h"

#include <cassert>
#include <memory>
#include <string>
#include <utility>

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
}
}
