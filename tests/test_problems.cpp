#include "problems/Problem.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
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

    // Test 1: Multiple waypoints
    std::cout << "Test 1: Multiple waypoints\n";
    problem.setStops({a, c, d});
    printResult(problem.solve(g));

    // Test 2: Two stops
    std::cout << "Test 2: Two stops\n";
    problem.setStops({a, d});
    printResult(problem.solve(g));

    return 0;
}