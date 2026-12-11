// Owner: B. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "problems/Problem.h"

#include <cassert>
#include <memory>

namespace pf {
void contractsB() {
    // W1: a waypoint result's totalCost equals the sum of its legs (1 + 2, by hand)
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    g.addTwoWayEdge(0, 1, 1);
    g.addTwoWayEdge(1, 2, 2);
    WaypointProblem p;
    p.setPathfinder(std::make_unique<BFS>());
    p.setStops({0, 1, 2});
    ProblemResult r = p.solve(g);
    assert(r.legs.size() == 2 && r.totalCost == 3);
}
}
