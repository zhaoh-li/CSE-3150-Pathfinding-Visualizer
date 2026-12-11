#include "core/Algorithm.h"
#include "core/FindPath.h"
#include <cassert>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace pf;

// 0 -> 1 -> 2 -> 3, weights 1, 2, 3
static void testStraightLine() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addEdge(0, 1, 1);
    g.addEdge(1, 2, 2);
    g.addEdge(2, 3, 3);

    BFS bfs;
    Path p = findPath(bfs, g, 0, 3);

    assert((p == Path{0, 1, 2, 3}));
    assert(bfs.stats().pathCost == 6);       // sum of real weights, worked out by hand
    assert(bfs.stats().pathLength == 3);     // edges, not nodes
    assert(bfs.stats().nodesExpanded == 4);  // 0, 1, 2, then the goal 3
    assert(!bfs.step());                     // step() after finishing stays false
}

// 0 -> 1, node 2 is cut off
static void testUnreachable() {
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    g.addEdge(0, 1, 1);

    BFS bfs;
    assert(findPath(bfs, g, 0, 2).empty());
    assert(bfs.stats().pathCost == 0);
    assert(!bfs.step());
}

static void testStartEqualsGoal() {
    Graph g;
    g.addNode();
    g.addNode();
    g.addEdge(0, 1, 1);

    BFS bfs;
    assert((findPath(bfs, g, 1, 1) == Path{1}));
    assert(bfs.stats().pathLength == 0);
    assert(!bfs.step());
}

static void testInvalidIds() {
    Graph g;
    g.addNode();
    g.addNode();
    g.addEdge(0, 1, 1);

    BFS bfs;
    assert(findPath(bfs, g, -1, 1).empty());   // no crash, empty path
    assert(findPath(bfs, g, 0, -1).empty());
    assert(findPath(bfs, g, 0, 99).empty());
    assert((findPath(bfs, g, 0, 1) == Path{0, 1}));   // start() again resets everything
}

// Graph: a duplicate edge keeps the cheaper weight; zero or negative weights are ignored
static void testGraphEdges() {
    Graph g;
    for (int i = 0; i < 2; ++i) g.addNode();
    g.addEdge(0, 1, 5);
    g.addEdge(0, 1, 2);                       // cheaper duplicate replaces it
    g.addEdge(0, 1, 7);                       // dearer duplicate is ignored
    assert(g.neighbors(0).size() == 1 && g.neighbors(0)[0].weight == 2);
    g.addEdge(1, 0, 0);
    g.addEdge(1, 0, -3);
    assert(g.neighbors(1).empty());
}

// GridGraph: id() and cell() are exact opposites, and node positions are their cells
static void testGridIds() {
    GridGraph g(4, 3);
    assert(g.nodeCount() == 12);
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 4; ++x) {
            NodeId id = g.id(x, y);
            assert(id == y * 4 + x);
            assert((g.cell(id) == std::pair<int, int>{x, y}));
            assert(g.node(id).x == x && g.node(id).y == y);
        }
}

// 0-1-2-3 costs 1 each, plus a direct 0-3 edge costing 10 (all one-way).
// BFS takes the fewest edges (0,3: cost 10); Dijkstra the cheapest (0,1,2,3: cost 3).
static void testBfsVsDijkstra() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addEdge(0, 1, 1);
    g.addEdge(1, 2, 1);
    g.addEdge(2, 3, 1);
    g.addEdge(0, 3, 10);

    BFS bfs;
    assert((findPath(bfs, g, 0, 3) == Path{0, 3}));
    assert(bfs.stats().pathCost == 10);

    Dijkstra dijkstra;
    assert((findPath(dijkstra, g, 0, 3) == Path{0, 1, 2, 3}));
    assert(dijkstra.stats().pathCost == 3);
    assert(dijkstra.stats().pathLength == 3);
    assert(dijkstra.stats().nodesExpanded == 4);   // 0, 1, 2, then the goal 3
    assert(!dijkstra.step());
}

// Node 1 is first queued at cost 5, then found again at cost 2 through node 2.
// The old (5, 1) entry is popped before the goal and must be skipped, not counted.
// By hand: expand 0, 2, 1, then 3; path 0-2-1-3 costs 1 + 1 + 10 = 12.
static void testDijkstraSkipsOldEntries() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addEdge(0, 1, 5);
    g.addEdge(0, 2, 1);
    g.addEdge(2, 1, 1);
    g.addEdge(1, 3, 10);

    Dijkstra dijkstra;
    assert((findPath(dijkstra, g, 0, 3) == Path{0, 2, 1, 3}));
    assert(dijkstra.stats().pathCost == 12);
    assert(dijkstra.stats().nodesExpanded == 4);
}

// The same edge cases as BFS: unreachable, start = goal, invalid IDs, restarting
static void testDijkstraEdgeCases() {
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    g.addEdge(0, 1, 1);                       // node 2 is cut off

    Dijkstra dijkstra;
    assert(findPath(dijkstra, g, 0, 2).empty());
    assert(dijkstra.stats().pathCost == 0);
    assert(!dijkstra.step());

    assert((findPath(dijkstra, g, 1, 1) == Path{1}));
    assert(dijkstra.stats().pathLength == 0);
    assert(!dijkstra.step());

    assert(findPath(dijkstra, g, -1, 1).empty());
    assert(findPath(dijkstra, g, 0, 99).empty());
    assert((findPath(dijkstra, g, 0, 1) == Path{0, 1}));   // start() again resets everything
}

// Every name in names() can be created; an unknown name gives nullptr
static void testFactory() {
    std::vector<std::string> names = PathfinderFactory::names();
    assert((names == std::vector<std::string>{"BFS", "Dijkstra"}));
    for (const std::string& name : names) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        assert(pf && pf->name() == name);
    }
    assert(PathfinderFactory::create("NoSuchAlgorithm") == nullptr);
}

int main() {
    testStraightLine();
    testUnreachable();
    testStartEqualsGoal();
    testInvalidIds();
    testGraphEdges();
    testGridIds();
    testBfsVsDijkstra();
    testDijkstraSkipsOldEntries();
    testDijkstraEdgeCases();
    testFactory();
    std::cout << "test_core: all passed\n";
}
