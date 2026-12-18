#include "problems/Problem.h"
#include "problems/Tour.h"
#include "problems/SpanningTree.h"
#include "problems/ProblemFactory.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
#include <iostream>
#include <memory>
#include <cassert>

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

    // Week 1: Waypoint tests
    WaypointProblem problem;
    problem.setPathfinder(std::make_unique<BFS>());

    // Test 1: Multiple waypoints
    std::cout << "Test 1: Multiple waypoints\n";
    problem.setStops({a, c, d});
    auto r1 = problem.solve(g);
    printResult(r1);

    assert(r1.legs.size() == 2);
    assert(r1.totalCost == 3);

    // Test 2: Two stops
    std::cout << "Test 2: Two stops\n";
    problem.setStops({a, d});
    auto r2 = problem.solve(g);
    printResult(r2);

    assert(r2.legs.size() == 1);
    assert(r2.totalCost == 3);

    // Test 3: Unreachable stop
    std::cout << "Test 3: Unreachable stop\n";
    problem.setStops({a, c, e});
    auto r3 = problem.solve(g);
    printResult(r3);

    assert(r3.legs.empty());
    assert(r3.totalCost == 0);

    // Test 4: Repeated stop
    std::cout << "Test 4: Repeated stop\n";
    problem.setStops({a, a, b});
    auto r4 = problem.solve(g);
    printResult(r4);

    assert(r4.legs.size() == 2);
    assert(r4.totalCost == 1);

    // Test 5: Empty stops
    std::cout << "Test 5: Empty stops\n";
    problem.setStops({});
    auto r5 = problem.solve(g);

    assert(r5.legs.empty());
    assert(r5.totalCost == 0);

    // Week 2: Tour tests
    TourProblem tour;
    tour.setPathfinder(std::make_unique<BFS>());

    // Test 6: Complete tour
    std::cout << "Test 6: Complete tour\n";
    tour.setStops({a, c, b, d});
    auto r6 = tour.solve(g);
    printResult(r6);

    assert(r6.legs.size() == 4);
    assert(r6.totalCost == 6);
    assert(r6.legs.front().front() == a);
    assert(r6.legs.back().back() == a);

    // Test 7: Two-stop tour
    std::cout << "Test 7: Two-stop tour\n";
    tour.setStops({a, c});
    auto r7 = tour.solve(g);
    printResult(r7);

    assert(r7.legs.size() == 2);
    assert(r7.totalCost == 4);

    // Test 8: Disconnected tour
    std::cout << "Test 8: Disconnected tour\n";
    tour.setStops({a, b, e});
    auto r8 = tour.solve(g);
    printResult(r8);

    assert(r8.legs.empty());
    assert(r8.totalCost == 0);

    // Test 9: Single-stop tour
    std::cout << "Test 9: Single-stop tour\n";
    tour.setStops({a});
    auto r9 = tour.solve(g);
    printResult(r9);

    assert(r9.legs.size() == 1);
    assert(r9.totalCost == 0);

    // Week 3: Minimum spanning tree tests
    SpanningTreeProblem tree;
    tree.setPathfinder(std::make_unique<BFS>());

    // Test 10: Connect all four stops
    std::cout << "Test 10: Minimum spanning tree\n";
    tree.setStops({a, b, c, d});
    auto r10 = tree.solve(g);
    printResult(r10);

    assert(r10.legs.size() == 3);
    assert(r10.totalCost == 3);

    // Test 11: Disconnected tree
    std::cout << "Test 11: Disconnected tree\n";
    tree.setStops({a, b, e});
    auto r11 = tree.solve(g);
    printResult(r11);

    assert(r11.legs.empty());
    assert(r11.totalCost == 0);

    // Test 12: Two-stop tree
    std::cout << "Test 12: Two-stop tree\n";
    tree.setStops({a, d});
    auto r12 = tree.solve(g);
    printResult(r12);

    assert(r12.legs.size() == 1);
    assert(r12.totalCost == 3);

    // Week 4: Factory and integration tests

    // Test 13: Create problem modes
    std::cout << "Test 13: Problem factory\n";

    auto p1 = problemFactory("Waypoints");
    auto p2 = problemFactory("Tour (exact)");
    auto p3 = problemFactory("Minimum Spanning Tree");

    assert(p1 != nullptr);
    assert(p2 != nullptr);
    assert(p3 != nullptr);

    assert(p1->name() == "Waypoints");
    assert(p2->name() == "Tour (exact)");
    assert(p3->name() == "Minimum Spanning Tree");

    // Test 14: Invalid problem mode
    std::cout << "Test 14: Invalid problem mode\n";

    auto invalid = problemFactory("Unknown");
    assert(invalid == nullptr);

    // Test 15: Tour using factory
    std::cout << "Test 15: Factory tour\n";

    g.addTwoWayEdge(d, a, 1);

    p2->setPathfinder(std::make_unique<BFS>());
    p2->setStops({a, c, b, d});

    auto r15 = p2->solve(g);
    printResult(r15);

    assert(r15.totalCost == 4);
    assert(r15.legs.size() == 4);

    // Test 16: MST using factory
    std::cout << "Test 16: Factory MST\n";

    p3->setPathfinder(std::make_unique<BFS>());
    p3->setStops({a, b, c, d});

    auto r16 = p3->solve(g);
    printResult(r16);

    assert(r16.totalCost == 3);
    assert(r16.legs.size() == 3);

    std::cout << "All 16 tests passed!\n";

    return 0;
}