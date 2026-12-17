#include "core/Algorithm.h"
#include "core/Factory.h"
#include "core/FindPath.h"
#include "core/MinHeap.h"
#include "core/Timer.h"
#include "gen/Generator.h"
#include "geo/OsmLoader.h"
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <queue>
#include <optional>
#include <random>
#include <string>
#include <thread>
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

// A 5 x 1 corridor beside a dead end: 2 is the start, 4 the goal, all costs 1.
// By hand: A* expands 2, 3, 4. Dijkstra also expands 1, which is as close as 3 but the wrong way.
static void testAStarHeadsForGoal() {
    GridGraph g(5, 1);
    for (int x = 0; x < 4; ++x) g.addTwoWayEdge(g.id(x, 0), g.id(x + 1, 0), 1);

    AStar astar;
    assert((findPath(astar, g, 2, 4) == Path{2, 3, 4}));
    assert(astar.stats().pathCost == 2);
    assert(astar.stats().nodesExpanded == 3);

    Dijkstra dijkstra;
    findPath(dijkstra, g, 2, 4);
    assert(dijkstra.stats().nodesExpanded > astar.stats().nodesExpanded);

    astar.setWeight(0);                                  // weight 0 behaves like Dijkstra
    findPath(astar, g, 2, 4);
    assert(astar.stats().nodesExpanded == dijkstra.stats().nodesExpanded);
}

// step() must not return true when only outdated queue entries are left.
// Node 1 is queued at cost 5, then at cost 2. After 0, 2 and 1 nothing is left to expand.
static void testNoEmptyLastStep() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addEdge(0, 1, 5);
    g.addEdge(0, 2, 1);
    g.addEdge(2, 1, 1);                                  // node 3 is unreachable

    Dijkstra dijkstra;
    dijkstra.start(g, 0, 3);
    assert(dijkstra.step());                             // expands 0
    assert(dijkstra.step());                             // expands 2
    assert(!dijkstra.step());                            // expands 1: that was the last one
    assert(dijkstra.stats().nodesExpanded == 3);
}

// 0 connects to 1, 2 and 3; 2 connects to 1; 1 connects to 4 (the goal). One-way.
// By hand: DFS pushes 1, 2, 3 and takes the newest first. 3 is a dead end, then 2 leads to 1,
// then 4. So 1 is reached through 2, although 0 saw it first, and is expanded only once.
static void testDfsGoesDeep() {
    Graph g;
    for (int i = 0; i < 5; ++i) g.addNode();
    g.addEdge(0, 1, 1);
    g.addEdge(0, 2, 1);
    g.addEdge(0, 3, 1);
    g.addEdge(2, 1, 1);
    g.addEdge(1, 4, 1);

    DFS dfs;
    assert((findPath(dfs, g, 0, 4) == Path{0, 2, 1, 4}));
    assert(dfs.stats().pathCost == 3);
    assert(dfs.stats().nodesExpanded == 5);              // 0, 3, 2, 1, 4
}

// A 3 x 2 grid with water (cost 5) in the top middle; start top left, goal top right.
// By hand: straight through the water costs 5 + 1 = 6; around the bottom costs 4.
// Greedy goes straight anyway, A* goes around.
static void testGreedyIgnoresCost() {
    GridGraph g(3, 2);
    auto link = [&](int x1, int y1, int x2, int y2) {
        auto cost = [](int x, int y) { return Cost(x == 1 && y == 0 ? 5 : 1); };
        g.addEdge(g.id(x1, y1), g.id(x2, y2), cost(x2, y2));
        g.addEdge(g.id(x2, y2), g.id(x1, y1), cost(x1, y1));
    };
    link(0, 0, 1, 0);
    link(1, 0, 2, 0);
    link(0, 1, 1, 1);
    link(1, 1, 2, 1);
    for (int x = 0; x < 3; ++x) link(x, 0, x, 1);

    GreedyBestFirst greedy;
    assert((findPath(greedy, g, g.id(0, 0), g.id(2, 0)) == Path{0, 1, 2}));
    assert(greedy.stats().pathCost == 6);

    AStar astar;
    assert((findPath(astar, g, g.id(0, 0), g.id(2, 0)) == Path{0, 3, 4, 5, 2}));
    assert(astar.stats().pathCost == 4);
}

// Only the time inside start() and step() counts, not the pauses in between
static void testTiming() {
    using namespace std::chrono_literals;
    assert(timeIt([] { std::this_thread::sleep_for(2ms); }) >= 2000);

    GridGraph g(5, 1);
    for (int x = 0; x < 4; ++x) g.addTwoWayEdge(g.id(x, 0), g.id(x + 1, 0), 1);
    for (const std::string& name : PathfinderFactory::names()) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        const double wall = timeIt([&] {
            pf->start(g, 0, 4);
            do std::this_thread::sleep_for(5ms); while (pf->step());
        });
        const double searching = pf->stats().micros;
        assert(searching > 0);
        assert(wall - searching >= 5000);                // at least one 5 ms pause was left out

        assert(!pf->step());
        assert(pf->stats().micros == searching);         // calls after finishing add nothing
    }
}

// Every expanded node ends up Visited or Path, so a node expanded twice would make
// nodesExpanded larger than the number of such nodes.
// W4: Bidirectional can finish with a path node only reached, never expanded (where the two
// sides meet, or the goal), so for it the count lies between the Visited and the Visited + Path nodes.
static bool expandedEachNodeOnce(const Pathfinder& pf, const Graph& g) {
    int visited = 0, onPath = 0;
    for (NodeId id = 0; id < g.nodeCount(); ++id) {
        if (pf.state(id) == NodeState::Visited) ++visited;
        if (pf.state(id) == NodeState::Path) ++onPath;
    }
    const int expanded = pf.stats().nodesExpanded;
    if (pf.name() == "Bidirectional") return visited <= expanded && expanded <= visited + onPath;
    return expanded == visited + onPath;
}

// 20 seeded random-wall maps with mud and water scattered on them, so cost and steps differ
static void testSeededMaps() {
    const int w = 40, h = 30;
    int withRoute = 0, bfsCostlier = 0, aStarFewer = 0;

    for (unsigned seed = 1; seed <= 20; ++seed) {
        Map map = RandomWallGenerator().generate(w, h, seed);
        std::mt19937 rng(seed);
        for (int y = 1; y < h - 1; ++y)
            for (int x = 1; x < w - 1; ++x) {
                if (map.at(x, y) == Terrain::Wall) continue;
                const unsigned roll = rng() % 10;        // 30% mud, 20% water, the rest grass
                if (roll < 3) map.set(x, y, Terrain::Mud);
                else if (roll < 5) map.set(x, y, Terrain::Water);
            }
        map.set(1, 1, Terrain::Grass);
        map.set(w - 2, h - 2, Terrain::Grass);
        const GridGraph g = map.toGraph();
        const NodeId start = g.id(1, 1), goal = g.id(w - 2, h - 2);

        Dijkstra dijkstra;
        const bool route = !findPath(dijkstra, g, start, goal).empty();
        const Cost best = dijkstra.stats().pathCost;
        const int expanded = dijkstra.stats().nodesExpanded;

        // All of them agree on whether a route exists, none beats Dijkstra, none expands a node twice
        for (const std::string& name : PathfinderFactory::names()) {
            std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
            assert(findPath(*pf, g, start, goal).empty() == !route);
            assert(pf->stats().pathCost >= best);
            assert(expandedEachNodeOnce(*pf, g));
            if (name == "BFS" && pf->stats().pathCost > best) ++bfsCostlier;
        }

        AStar astar;                                     // weight 1: cheapest route, no extra work
        findPath(astar, g, start, goal);
        assert(astar.stats().pathCost == best);
        assert(astar.stats().nodesExpanded <= expanded);
        if (astar.stats().nodesExpanded < expanded) ++aStarFewer;

        astar.setWeight(0);                              // weight 0: exactly Dijkstra
        assert(findPath(astar, g, start, goal) == dijkstra.path());
        assert(astar.stats().pathCost == best && astar.stats().nodesExpanded == expanded);

        astar.setWeight(3);                              // above 1: may cost more, never less
        findPath(astar, g, start, goal);
        assert(astar.stats().pathCost >= best);

        if (route) ++withRoute;
    }

    // Make sure the maps really put the checks to work
    std::cout << "20 maps: " << withRoute << " with a route; BFS cost more than Dijkstra on " << bfsCostlier
              << "; A* expanded fewer nodes on " << aStarFewer << "\n";
    assert(withRoute >= 10 && bfsCostlier >= 10 && aStarFewer >= 10);
}

// Every name in names() can be created; an unknown name gives nullptr
static void testFactory() {
    std::vector<std::string> names = PathfinderFactory::names();
    assert((names == std::vector<std::string>{"A*", "BFS", "Bidirectional", "DFS", "Dijkstra", "Greedy"}));
    for (const std::string& name : names) {
        std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
        assert(pf && pf->name() == name);
    }
    assert(PathfinderFactory::create("NoSuchAlgorithm") == nullptr);
}

// Factory<Base>: unknown names give nullptr, a name added again replaces the old one,
// and names() comes out sorted whatever order they were added in
static void testFactoryTemplate() {
    Factory<Pathfinder> f;
    assert(f.names().empty() && f.create("BFS") == nullptr);
    f.add("Dijkstra", [] { return std::make_unique<Dijkstra>(); });
    f.add("BFS", [] { return std::make_unique<Dijkstra>(); });   // wrong on purpose, replaced next
    f.add("BFS", [] { return std::make_unique<BFS>(); });
    assert((f.names() == std::vector<std::string>{"BFS", "Dijkstra"}));
    assert(f.create("BFS")->name() == "BFS");
    assert(f.create("Dijkstra")->name() == "Dijkstra");
    assert(f.create("bfs") == nullptr);                           // names are case-sensitive
}

// Blocking: one direction only, twice does nothing, missing edges are ignored, the search
// goes around a blocked edge, and unblocking brings back the old route cost
static void testBlocking() {
    // 0 -1- 1 -1- 2 (cheap way), and 0 -5- 2 (direct, expensive), all two-way
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    g.addTwoWayEdge(0, 1, 1);
    g.addTwoWayEdge(1, 2, 1);
    g.addTwoWayEdge(0, 2, 5);

    g.setEdgeBlocked(0, 1, true);
    assert(g.isEdgeBlocked(0, 1) && !g.isEdgeBlocked(1, 0));   // the other direction stays open
    assert(g.neighbors(0).size() == 1 && g.neighbors(0)[0].to == 2);
    assert(g.neighbors(1).size() == 2);

    g.setEdgeBlocked(0, 1, true);                               // twice: still one entry
    assert(g.blockedEdges().size() == 1);
    assert(g.blockedEdges()[0].first == 0 && g.blockedEdges()[0].second.to == 1);
    assert(g.blockedEdges()[0].second.weight == 1);            // weight kept

    g.setEdgeBlocked(1, 1, true);                               // edges that don't exist: ignored
    g.setEdgeBlocked(2, 1, false);                              // unblocking an open edge: ignored
    assert(g.blockedEdges().size() == 1 && g.neighbors(2).size() == 2);
    assert(!g.isEdgeBlocked(1, 1));

    Dijkstra d;
    assert(findPath(d, g, 0, 2) == (Path{0, 2}) && d.stats().pathCost == 5);   // goes around the block
    g.setEdgeBlocked(0, 1, false);
    assert(g.blockedEdges().empty() && !g.isEdgeBlocked(0, 1));
    assert(g.neighbors(0).back().to == 1);                      // it comes back at the end of the list
    findPath(d, g, 0, 2);
    assert(d.stats().pathCost == 2);                            // compare cost, not nodes (ties may differ)
}

// MinHeap gives the same order as std::priority_queue with std::greater<>, over 10,000 random
// pushes mixed with pops, including many duplicates and (cost, node) pairs like Dijkstra's
static void testMinHeap() {
    MinHeap<int> empty;
    assert(empty.empty() && empty.size() == 0);

    MinHeap<int> dup;                                            // duplicates all come out
    for (int v : {3, 1, 3, 1, 2}) dup.push(v);
    std::vector<int> out;
    while (!dup.empty()) { out.push_back(dup.top()); dup.pop(); }
    assert((out == std::vector<int>{1, 1, 2, 3, 3}));

    std::mt19937 rng(7);
    MinHeap<std::pair<Cost, NodeId>> heap;
    std::priority_queue<std::pair<Cost, NodeId>, std::vector<std::pair<Cost, NodeId>>, std::greater<>> ref;
    for (int i = 0; i < 10000; ++i) {
        const std::pair<Cost, NodeId> item{static_cast<Cost>(rng() % 100), static_cast<NodeId>(rng() % 50)};
        heap.push(item);
        ref.push(item);
        if (rng() % 3 == 0) {                                    // pop now and then, as a search does
            assert(heap.top() == ref.top());
            heap.pop();
            ref.pop();
        }
        assert(heap.size() == static_cast<int>(ref.size()));
    }
    while (!ref.empty()) {
        assert(heap.top() == ref.top());
        heap.pop();
        ref.pop();
    }
    assert(heap.empty());
}

// Travel-time weights, like E's road maps: positions in meters, each edge costs
// length / speed seconds. With scale 1 / top speed, A* matches Dijkstra's cost.
// Without it, the meters heuristic overestimates seconds and A* can return a worse route.
static void testHeuristicScale() {
    const float top = 10.0f;                                     // m/s, the fastest road
    Graph g;
    g.addNode(0, 0);       // 0 start
    g.addNode(100, 0);     // 1 straight toward the goal, but a slow road (2 m/s)
    g.addNode(200, 0);     // 2 goal
    g.addNode(100, 100);   // 3 a detour on fast roads (10 m/s)
    auto edge = [&](NodeId a, NodeId b, float speed) {
        const Node& p = g.node(a);
        const Node& q = g.node(b);
        g.addTwoWayEdge(a, b, std::hypot(p.x - q.x, p.y - q.y) / speed);
    };
    edge(0, 1, 2.0f);
    edge(1, 2, 2.0f);
    edge(0, 3, top);
    edge(3, 2, top);

    Dijkstra d;
    findPath(d, g, 0, 2);
    assert((d.path() == Path{0, 3, 2}));                         // ~28 s on fast roads beats 100 s

    AStar scaled;
    scaled.setHeuristicScale(1.0f / top);
    findPath(scaled, g, 0, 2);
    assert(std::abs(scaled.stats().pathCost - d.stats().pathCost) < 1e-3f);

    AStar unscaled;                                              // the heuristic is ~10x too big here
    findPath(unscaled, g, 0, 2);
    assert(unscaled.stats().pathCost > d.stats().pathCost);      // shows why the scale matters

    for (const char* name : {"BFS", "DFS", "Dijkstra"}) {        // the others ignore it
        std::unique_ptr<Pathfinder> a = PathfinderFactory::create(name), b = PathfinderFactory::create(name);
        b->setHeuristicScale(0.01f);
        findPath(*a, g, 0, 2);
        findPath(*b, g, 0, 2);
        assert(a->path() == b->path() && a->stats().nodesExpanded == b->stats().nodesExpanded);
    }
}

// A path that really runs start -> goal over edges that exist, costing what stats() says
static bool realPath(const Graph& g, const Path& p, NodeId start, NodeId goal, Cost cost) {
    if (p.empty() || p.front() != start || p.back() != goal) return false;
    Cost total = 0;
    for (std::size_t i = 1; i < p.size(); ++i) {
        bool found = false;
        for (const Edge& e : g.neighbors(p[i - 1]))
            if (e.to == p[i]) { total += e.weight; found = true; break; }
        if (!found) return false;
    }
    return std::fabs(total - cost) < 1e-3f;
}

// Bidirectional finds a route exactly when Dijkstra does, at the same cost
static void sameAsDijkstra(const Graph& g, NodeId start, NodeId goal) {
    Dijkstra dijkstra;
    Bidirectional both;
    const Path d = findPath(dijkstra, g, start, goal);
    const Path b = findPath(both, g, start, goal);
    assert(d.empty() == b.empty());
    if (b.empty()) return;
    assert(std::fabs(both.stats().pathCost - dijkstra.stats().pathCost) < 1e-3f * (1 + dijkstra.stats().pathCost));
    assert(realPath(g, b, start, goal, both.stats().pathCost));
    assert(both.stats().pathLength == static_cast<int>(b.size()) - 1);
    assert(expandedEachNodeOnce(both, g));               // no node expanded by both sides
}

// W4 (stretch): bidirectional search against Dijkstra on one-way graphs, grids, a blocked
// edge and the real campus (walking, and driving with its one-way roads)
static void testBidirectional() {
    // 300 small random graphs with one-way edges: a backward search that followed edges the
    // wrong way round, or stopped at the first meeting, would get some of these wrong
    std::mt19937 rng(7);
    int routes = 0;
    for (int round = 0; round < 300; ++round) {
        Graph g;
        const int n = 6 + static_cast<int>(rng() % 25);
        for (int i = 0; i < n; ++i) g.addNode(static_cast<float>(i), 0);
        const int edges = n * (1 + static_cast<int>(rng() % 3));
        for (int i = 0; i < edges; ++i)
            g.addEdge(static_cast<NodeId>(rng() % n), static_cast<NodeId>(rng() % n), static_cast<Cost>(1 + rng() % 9));
        const NodeId s = static_cast<NodeId>(rng() % n), t = static_cast<NodeId>(rng() % n);
        sameAsDijkstra(g, s, t);
        Dijkstra d;
        if (s != t && !findPath(d, g, s, t).empty()) ++routes;
    }
    assert(routes >= 100);                               // most rounds really have a route to check

    // The seeded grid maps, corner to corner, plus one blocked edge on the route
    int fewer = 0;
    long dijkstraTotal = 0, bothTotal = 0;
    for (unsigned seed = 1; seed <= 20; ++seed) {
        Map map = RandomWallGenerator().generate(40, 30, seed);
        std::mt19937 terrain(seed);
        for (int y = 1; y < 29; ++y)
            for (int x = 1; x < 39; ++x)
                if (map.at(x, y) != Terrain::Wall && terrain() % 3 == 0) map.set(x, y, Terrain::Mud);
        map.set(1, 1, Terrain::Grass);
        map.set(38, 28, Terrain::Grass);
        GridGraph g = map.toGraph();
        const NodeId s = g.id(1, 1), t = g.id(38, 28);
        sameAsDijkstra(g, s, t);
        Dijkstra d;
        Bidirectional b;
        const Path route = findPath(d, g, s, t);
        findPath(b, g, s, t);
        if (b.stats().nodesExpanded < d.stats().nodesExpanded) ++fewer;
        dijkstraTotal += d.stats().nodesExpanded;
        bothTotal += b.stats().nodesExpanded;
        if (route.size() > 4) {
            g.setEdgeBlocked(route[2], route[3], true);  // one direction only: the backward
            sameAsDijkstra(g, s, t);                     // search must not use it either
        }
    }
    std::cout << "Bidirectional expanded fewer nodes than Dijkstra on " << fewer << " of 20 maps (" << bothTotal
              << " vs " << dijkstraTotal << " in total)\n";
    // Two searches that meet in the middle cover about half the area of one (here 55%). A
    // search that only ever went forward would still be right, but save nothing.
    assert(fewer >= 10 && bothTotal * 10 <= dijkstraTotal * 8);

    // The campus, read from the pathfinder folder (ctest runs this test there)
    for (TravelMode mode : {TravelMode::Walk, TravelMode::Drive}) {
        std::optional<RoadMap> campus = OsmLoader::load("data/uconn_storrs_roads.json", mode);
        assert(campus);
        const NodeId n = campus->graph.nodeCount();
        for (NodeId i = 0; i < 10; ++i) sameAsDijkstra(campus->graph, (i * 7919) % n, (i * 104729 + 13) % n);
    }
    std::cout << "Bidirectional matches Dijkstra on 300 one-way graphs, 20 maps and the campus\n";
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
    testAStarHeadsForGoal();
    testNoEmptyLastStep();
    testDfsGoesDeep();
    testGreedyIgnoresCost();
    testTiming();
    testSeededMaps();
    testFactory();
    testFactoryTemplate();
    testBlocking();
    testMinHeap();
    testHeuristicScale();
    testBidirectional();
    std::cout << "test_core: all passed\n";
}
