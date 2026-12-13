#include "problems/Problem.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
#include <cassert>
#include <iostream>
#include <memory>

using namespace pf;

// Print all legs and the total cost
void printResult(const ProblemResult& result) {
    if (result.legs.empty()) {
        std::cout << "No route found\n";
    }

    for (std::size_t i = 0; i < result.legs.size(); ++i) {
        std::cout << "Leg " << i + 1 << ": ";

        for (NodeId node : result.legs[i]) {
            std::cout << node << " ";
        }

        std::cout << "\n";
    }

    std::cout << "Total cost: "
              << result.totalCost << "\n\n";
}

int main() {
    Graph g;

    // Create five nodes
    NodeId a = g.addNode();
    NodeId b = g.addNode();
    NodeId c = g.addNode();
    NodeId d = g.addNode();
    NodeId e = g.addNode();

    // Connect four nodes
    g.addTwoWayEdge(a, b, 1);
    g.addTwoWayEdge(b, c, 1);
    g.addTwoWayEdge(c, d, 1);

    // Node e remains disconnected

    WaypointProblem problem;
    problem.setPathfinder(std::make_unique<BFS>());

    // Test 1: Multiple waypoints (by hand: a-b-c costs 2, c-d costs 1)
    std::cout << "Test 1: Multiple waypoints\n";
    problem.setStops({a, c, d});
    ProblemResult r1 = problem.solve(g);
    printResult(r1);
    assert(r1.legs.size() == 2 && r1.totalCost == 3);
    assert(r1.micros > 0);                               // the solve was timed
    assert((r1.legs[0] == Path{a, b, c}) && (r1.legs[1] == Path{c, d}));

    // Test 2: Two stops (a plain shortest path, cost 3)
    std::cout << "Test 2: Two stops\n";
    problem.setStops({a, d});
    ProblemResult r2 = problem.solve(g);
    printResult(r2);
    assert(r2.legs.size() == 1 && r2.totalCost == 3);
    assert((r2.legs[0] == Path{a, b, c, d}));

    // Test 3: Unreachable middle stop throws the whole route away
    std::cout << "Test 3: Unreachable stop\n";
    problem.setStops({a, e, d});
    ProblemResult r3 = problem.solve(g);
    printResult(r3);
    assert(r3.legs.empty() && r3.totalCost == 0);

    // Test 4: Edge cases
    problem.setStops({});
    assert(problem.solve(g).legs.empty());              // 0 stops: empty

    problem.setStops({a});
    ProblemResult r4 = problem.solve(g);
    assert(r4.legs.size() == 1 && (r4.legs[0] == Path{a}) && r4.totalCost == 0);   // 1 stop

    problem.setStops({a, a, b});
    ProblemResult r5 = problem.solve(g);
    assert(r5.legs.size() == 2 && (r5.legs[0] == Path{a}) && r5.totalCost == 1);   // repeated stop

    // Test 5: No pathfinder set gives an empty result
    WaypointProblem noPathfinder;
    noPathfinder.setStops({a, b});
    assert(noPathfinder.solve(g).legs.empty());

    std::cout << "test_problems: all passed\n";

    return 0;
}