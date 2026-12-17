#include "problems/Problem.h"
#include "problems/Tour.h"
#include "problems/SpanningTree.h"
#include "core/FindPath.h"
#include "core/Algorithm.h"
#include "core/Graph.h"
#include "gen/Generator.h"
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <utility>
#include <memory>
#include <string>
#include <vector>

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

// A square A-B-C-D-A with sides costing 1 and both diagonals costing 5 (two-way).
// Stops given as A, C, B, D. By hand, with the cheapest route for every pair:
//   given order A,C,B,D,A = 2 + 1 + 2 + 1 = 6
//   around the square A,B,C,D,A = 1 + 1 + 1 + 1 = 4   <- the best (A,D,C,B also 4; first one wins)
// 3 stops to arrange after the start, so 3! = 6 orders are tried.
static void testTourSquare() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    const NodeId A = 0, B = 1, C = 2, D = 3;
    g.addTwoWayEdge(A, B, 1);
    g.addTwoWayEdge(B, C, 1);
    g.addTwoWayEdge(C, D, 1);
    g.addTwoWayEdge(D, A, 1);
    g.addTwoWayEdge(A, C, 5);
    g.addTwoWayEdge(B, D, 5);

    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setPathfinder(std::make_unique<Dijkstra>());
    tour.setStops({A, C, B, D});
    ProblemResult r = tour.solve(g);

    assert(r.totalCost == 4);
    assert((r.stopOrder == std::vector<NodeId>{A, B, C, D}));
    assert(r.legs.size() == 4);
    assert((r.legs[0] == Path{A, B}) && (r.legs[3] == Path{D, A}));   // ends back at the start
    assert(tour.ordersTried() == 6);
    assert(r.micros > 0);
    std::cout << "Tour on the square: cost " << r.totalCost << " (the given order would cost 6)\n";
}

// One-way triangle: A->B, B->C, C->A cost 1; the reverse edges cost 10.
// Stops A, C, B. By hand: A,C,B,A = 2 + 2 + 2 = 6 (each hop goes the long way round);
// A,B,C,A = 1 + 1 + 1 = 3. The direction matters.
static void testTourOneWay() {
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    const NodeId A = 0, B = 1, C = 2;
    g.addEdge(A, B, 1); g.addEdge(B, C, 1); g.addEdge(C, A, 1);
    g.addEdge(B, A, 10); g.addEdge(C, B, 10); g.addEdge(A, C, 10);

    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setPathfinder(std::make_unique<Dijkstra>());
    tour.setStops({A, C, B});
    ProblemResult r = tour.solve(g);
    assert(r.totalCost == 3);
    assert((r.stopOrder == std::vector<NodeId>{A, B, C}));
    assert(tour.ordersTried() == 2);
}

// The trip back to the start must be part of choosing the order.
// One-way edges: S->X 1, X->Y 1, Y->S 2, S->Y 1, Y->X 1, X->S 1. By hand:
//   S,X,Y without the return costs 2, with the return 2 + 2 = 4
//   S,Y,X without the return costs 2, with the return 2 + 1 = 3   <- the real best
// Ignoring the return would see a tie and keep S,X,Y.
static void testTourReturnMatters() {
    Graph g;
    for (int i = 0; i < 3; ++i) g.addNode();
    const NodeId S = 0, X = 1, Y = 2;
    g.addEdge(S, X, 1); g.addEdge(X, Y, 1); g.addEdge(Y, S, 2);
    g.addEdge(S, Y, 1); g.addEdge(Y, X, 1); g.addEdge(X, S, 1);

    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setPathfinder(std::make_unique<Dijkstra>());
    tour.setStops({S, X, Y});
    ProblemResult r = tour.solve(g);
    assert(r.totalCost == 3);
    assert((r.stopOrder == std::vector<NodeId>{S, Y, X}));
}

// The special cases, on the line a - b - c - d (cost 1 each, two-way) plus e on its own
static void testTourEdgeCases() {
    Graph g;
    for (int i = 0; i < 5; ++i) g.addNode();
    const NodeId a = 0, b = 1, c = 2, d = 3, e = 4;
    g.addTwoWayEdge(a, b, 1);
    g.addTwoWayEdge(b, c, 1);
    g.addTwoWayEdge(c, d, 1);

    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setStops({a, b});
    assert(tour.solve(g).legs.empty());                  // no pathfinder: empty

    tour.setPathfinder(std::make_unique<Dijkstra>());
    tour.setStops({});
    assert(tour.solve(g).legs.empty());                  // 0 stops: empty

    tour.setStops({c});
    ProblemResult one = tour.solve(g);                   // 1 stop: just the start, cost 0
    assert(one.legs.size() == 1 && (one.legs[0] == Path{c}) && one.totalCost == 0);

    tour.setStops({a, d});
    ProblemResult two = tour.solve(g);                   // 2 stops: there and back, 3 + 3
    assert(two.legs.size() == 2 && two.totalCost == 6);
    assert((two.legs[0] == Path{a, b, c, d}) && (two.legs[1] == Path{d, c, b, a}));

    tour.setStops({a, a, b});
    ProblemResult repeated = tour.solve(g);              // a repeated stop is kept, at cost 0
    assert(repeated.legs.size() == 3 && repeated.totalCost == 2);

    tour.setStops({a, e, d});
    ProblemResult unreachable = tour.solve(g);           // e can't be reached: empty
    assert(unreachable.legs.empty() && unreachable.totalCost == 0);

    tour.setStops({a, b, c, d, a, b, c, d, a});          // 9 stops: allowed, 8! orders
    ProblemResult nine = tour.solve(g);
    assert(!nine.legs.empty() && tour.ordersTried() == 40320);

    tour.setStops({a, b, c, d, a, b, c, d, a, b});       // 10 stops: over the limit, empty
    assert(tour.solve(g).legs.empty());
}

// The factory: every name can be created and reports that same name; names are sorted
static void testProblemFactory() {
    const std::vector<std::string> names = problemFactory().names();
    // W4: + "Tour (Held-Karp)", sorted before "Tour (exact)" (a capital H comes before a small e)
    assert((names == std::vector<std::string>{"MST", "Tour (Held-Karp)", "Tour (exact)", "Tour (nearest neighbor)", "Waypoints"}));
    for (const std::string& name : names) {
        std::unique_ptr<Problem> p = problemFactory().create(name);
        assert(p && p->name() == name);
    }
    assert(problemFactory().create("Nope") == nullptr);
}

// Nearest neighbor gets trapped. Stops S, A, B, C; two-way roads S-A 6, A-B 6, B-C 5, S-C 5, S-B 5.
// Cheapest routes: S-A 6, S-B 5, S-C 5, A-B 6, A-C 11 (through B or S), B-C 5. By hand:
//   nearest neighbor: S -> B (5; B and C tie, B was given first) -> C (5) -> A (11) -> S (6) = 27
//   exact:            S -> A (6) -> B (6) -> C (5) -> S (5)                                = 22
static void testNearestNeighbor() {
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    const NodeId S = 0, A = 1, B = 2, C = 3;
    g.addTwoWayEdge(S, A, 6);
    g.addTwoWayEdge(A, B, 6);
    g.addTwoWayEdge(B, C, 5);
    g.addTwoWayEdge(S, C, 5);
    g.addTwoWayEdge(S, B, 5);

    TourProblem nn(TourProblem::Method::NearestNeighbor), exact(TourProblem::Method::BruteForce);
    assert(nn.name() == "Tour (nearest neighbor)" && exact.name() == "Tour (exact)");
    for (TourProblem* t : {&nn, &exact}) {
        t->setPathfinder(std::make_unique<Dijkstra>());
        t->setStops({S, A, B, C});
    }
    const ProblemResult greedy = nn.solve(g), best = exact.solve(g);
    assert(greedy.totalCost == 27 && best.totalCost == 22);
    assert((greedy.stopOrder == std::vector<NodeId>{S, B, C, A}));
    assert(greedy.legs.size() == 4 && greedy.legs.back().back() == S);   // ends back at the start
    assert((greedy.legs[2] == Path{C, B, A} || greedy.legs[2] == Path{C, S, A}));   // the 11 leg

    // The same special cases as the exact tour, and no 9-stop limit
    nn.setStops({});
    assert(nn.solve(g).legs.empty());
    nn.setStops({A});
    assert(nn.solve(g).legs.size() == 1 && nn.solve(g).totalCost == 0);
    nn.setStops({S, A});
    assert(nn.solve(g).legs.size() == 2 && nn.solve(g).totalCost == 12);  // there and back
    nn.setStops({S, A, B, C, S, A, B, C, S, A, B, C});                    // 12 stops
    assert(!nn.solve(g).legs.empty());
    const NodeId island = g.addNode();
    nn.setStops({S, A, island, B});
    assert(nn.solve(g).legs.empty() && nn.solve(g).totalCost == 0);      // unreachable stop
    TourProblem noPf(TourProblem::Method::NearestNeighbor);
    noPf.setStops({S, A});
    assert(noPf.solve(g).legs.empty());
}

// For the report: nearest neighbor vs the exact tour on 50 generated maps with 7 stops each.
// Nearest neighbor is never cheaper.
static void testTourComparison() {
    RandomWallGenerator gen;
    int compared = 0, equal = 0;
    double sumPercent = 0, worstPercent = 0;
    for (unsigned seed = 1; seed <= 50; ++seed) {
        Map map = gen.generate(40, 30, seed);
        const GridGraph graph = map.toGraph();
        std::mt19937 rng(seed);
        std::vector<NodeId> stops;
        while (stops.size() < 7) {                        // random cells, moved into the main open area
            const auto [x, y] = mainAreaCellNear(map, 1 + static_cast<int>(rng() % 38), 1 + static_cast<int>(rng() % 28));
            stops.push_back(graph.id(x, y));
        }
        TourProblem nn(TourProblem::Method::NearestNeighbor), exact(TourProblem::Method::BruteForce);
        for (TourProblem* t : {&nn, &exact}) {
            t->setPathfinder(std::make_unique<Dijkstra>());
            t->setStops(stops);
        }
        const ProblemResult a = nn.solve(graph), b = exact.solve(graph);
        if (b.legs.empty() || a.legs.empty()) continue;
        assert(a.totalCost >= b.totalCost - 1e-3f);       // never cheaper than the exact tour
        ++compared;
        const double percent = 100.0 * (a.totalCost - b.totalCost) / b.totalCost;
        sumPercent += percent;
        worstPercent = std::max(worstPercent, percent);
        if (std::fabs(a.totalCost - b.totalCost) < 1e-3f) ++equal;
    }
    if (compared == 0) {
        std::cout << "Nearest neighbor vs exact tour: comparison unavailable\n";
        return;
    }
    std::cout << std::fixed << std::setprecision(1) << "Nearest neighbor vs exact tour (" << compared << " maps, 7 stops): "
              << sumPercent / compared << "% more on average, " << worstPercent << "% at worst, equal on "
              << equal << "\n";
    assert(compared >= 40);
}

// W4 (stretch): Held-Karp. Same cost as trying every order whenever both can solve it, never
// worse than nearest neighbor, up to 16 stops, and the same edge cases as the other tours.
static void testHeldKarp() {
    // maxStops: exact 9, Held-Karp 16, the rest no limit
    assert(TourProblem(TourProblem::Method::BruteForce).maxStops() == 9);
    assert(TourProblem(TourProblem::Method::HeldKarp).maxStops() == 16);
    assert(TourProblem(TourProblem::Method::NearestNeighbor).maxStops() == -1);
    assert(WaypointProblem().maxStops() == -1 && SpanningTreeProblem().maxStops() == -1);

    // The edge cases on a line a-b-c-d with e cut off, as for the exact tour
    Graph g;
    for (int i = 0; i < 5; ++i) g.addNode();
    const NodeId a = 0, b = 1, c = 2, d = 3, e = 4;
    g.addTwoWayEdge(a, b, 1);
    g.addTwoWayEdge(b, c, 1);
    g.addTwoWayEdge(c, d, 1);
    TourProblem hk(TourProblem::Method::HeldKarp);
    hk.setStops({a, b});
    assert(hk.solve(g).legs.empty());                    // no pathfinder: empty
    hk.setPathfinder(std::make_unique<Dijkstra>());
    hk.setStops({});
    assert(hk.solve(g).legs.empty());                    // 0 stops: empty
    hk.setStops({c});
    const ProblemResult one = hk.solve(g);               // 1 stop: just the start, cost 0
    assert(one.legs.size() == 1 && one.totalCost == 0);
    hk.setStops({a, d});
    const ProblemResult two = hk.solve(g);               // 2 stops: there and back
    assert(two.legs.size() == 2 && two.totalCost == 6 && (two.legs[0] == Path{a, b, c, d}));
    hk.setStops({a, a, b});                              // a repeated stop is kept, at cost 0
    assert(hk.solve(g).totalCost == 2);
    hk.setStops({a, e, d});                              // e can't be reached: empty
    const ProblemResult unreachable = hk.solve(g);
    assert(unreachable.legs.empty() && unreachable.totalCost == 0);

    // The trap from testNearestNeighbor: nearest neighbor 27, the cheapest tour 22
    Graph trap;
    for (int i = 0; i < 4; ++i) trap.addNode();
    trap.addTwoWayEdge(0, 1, 6);
    trap.addTwoWayEdge(1, 2, 6);
    trap.addTwoWayEdge(2, 3, 5);
    trap.addTwoWayEdge(0, 3, 5);
    trap.addTwoWayEdge(0, 2, 5);
    hk.setStops({0, 2, 3, 1});
    const ProblemResult cheapest = hk.solve(trap);
    assert(cheapest.totalCost == 22 && cheapest.legs.size() == 4 && cheapest.stopOrder.front() == 0);
    assert(cheapest.legs.front().front() == 0 && cheapest.legs.back().back() == 0);

    // Random grid maps: equal to the exact tour with up to 9 stops, never worse than nearest
    // neighbor with up to 16, and 17 is over the limit
    RandomWallGenerator gen;
    int compared = 0, big = 0;
    long long exactOrders = 0, heldKarpSteps = 0;
    for (unsigned seed = 1; seed <= 50; ++seed) {
        Map map = gen.generate(40, 30, seed);
        const GridGraph graph = map.toGraph();
        std::mt19937 rng(seed * 7 + 1);
        std::vector<NodeId> stops;
        const std::size_t count = seed <= 40 ? 2 + seed % 8 : 12 + seed % 5;   // 2..9, then 12..16
        while (stops.size() < count) {
            const auto [x, y] = mainAreaCellNear(map, 1 + static_cast<int>(rng() % 38), 1 + static_cast<int>(rng() % 28));
            stops.push_back(graph.id(x, y));
        }
        TourProblem held(TourProblem::Method::HeldKarp), other(count <= 9 ? TourProblem::Method::BruteForce
                                                                          : TourProblem::Method::NearestNeighbor);
        for (TourProblem* t : {&held, &other}) {
            t->setPathfinder(std::make_unique<Dijkstra>());
            t->setStops(stops);
        }
        const ProblemResult h = held.solve(graph), o = other.solve(graph);
        assert(h.legs.empty() == o.legs.empty());
        if (h.legs.empty()) continue;
        Cost sum = 0;                                    // the total is the sum of its legs, and
        for (std::size_t i = 0; i < h.legs.size(); ++i) {   // each leg starts where the last one ended
            if (i > 0) assert(h.legs[i].front() == h.legs[i - 1].back());
            sum += static_cast<Cost>(h.legs[i].size() - 1);  // random-wall maps are all grass: 1 per step
        }
        assert(h.legs.front().front() == stops[0] && h.legs.back().back() == stops[0]);
        assert(std::fabs(sum - h.totalCost) < 1e-3f && h.stopOrder.size() == count);
        if (count <= 9) {
            assert(std::fabs(h.totalCost - o.totalCost) < 1e-3f);   // the cheapest, like every-order
            ++compared;
            if (count == 9) {
                exactOrders += other.ordersTried();
                heldKarpSteps += held.ordersTried();
            }
        } else {
            assert(h.totalCost <= o.totalCost + 1e-3f);             // never worse than nearest neighbor
            ++big;
        }
    }
    assert(compared >= 35 && big >= 8);
    std::cout << "Held-Karp: same cost as the exact tour on " << compared << " maps; solved " << big
              << " maps with 12-16 stops. 9 stops: " << exactOrders << " orders vs " << heldKarpSteps << " steps\n";

    // 16 stops is the limit; 17 gives the empty result
    std::vector<NodeId> many;
    GridGraph open(10, 2);
    for (int x = 0; x < 10; ++x)
        for (int y = 0; y < 2; ++y) {
            if (x < 9) open.addTwoWayEdge(open.id(x, y), open.id(x + 1, y), 1);
            if (y < 1) open.addTwoWayEdge(open.id(x, y), open.id(x, y + 1), 1);
        }
    for (int i = 0; i < 16; ++i) many.push_back(i);
    hk.setStops(many);
    const ProblemResult sixteen = hk.solve(open);
    assert(!sixteen.legs.empty() && sixteen.legs.size() == 16);
    many.push_back(16);
    hk.setStops(many);
    assert(hk.solve(open).legs.empty());
}

// UnionFind: separate at first, unite once, joins carry over, and a long chain stays one set
static void testUnionFind() {
    UnionFind uf(6);
    for (NodeId i = 0; i < 6; ++i) assert(uf.find(i) == i);
    assert(uf.unite(0, 1));
    assert(!uf.unite(1, 0));                              // already joined
    assert(uf.unite(2, 3) && uf.unite(1, 2));
    assert(uf.find(0) == uf.find(3));                     // 0-1 and 2-3 joined through 1-2
    assert(uf.find(4) != uf.find(0) && uf.find(4) != uf.find(5));
    assert(!uf.unite(3, 0));
    assert(uf.unite(4, 5));                               // one of 4, 5 is now under the other
    // {0, 1, 2, 3} (taller) and {4, 5}: join through 5, which isn't its set's root. The whole
    // set {4, 5} must move, not just node 5.
    assert(uf.unite(0, 5) && !uf.unite(4, 3));
    for (NodeId i = 0; i < 6; ++i) assert(uf.find(i) == uf.find(0));    // must move whole sets

    const int n = 10000;                                  // a long chain, joined one link at a time
    UnionFind chain(n);
    for (NodeId i = 1; i < n; ++i) assert(chain.unite(i - 1, i));
    const NodeId root = chain.find(0);
    for (NodeId i = 0; i < n; ++i) assert(chain.find(i) == root);
    assert(!chain.unite(0, n - 1));
    UnionFind none(0);                                    // an empty one is fine
}

// How many separate pieces a graph has (a node with no edges, like a wall, is its own piece)
static int pieces(const Graph& g) {
    UnionFind uf(g.nodeCount());
    int count = g.nodeCount();
    for (NodeId id = 0; id < g.nodeCount(); ++id)
        for (const Edge& e : g.neighbors(id))
            if (uf.unite(id, e.to)) --count;
    return count;
}

// MST: a hand-worked graph, tie order, cheaper direction, a forest, blocked edges and a real map
static void testSpanningTree() {
    // Square 0-1-2-3 plus diagonal 0-2, all two-way: 0-1 costs 1, 1-2 2, 2-3 1, 3-0 3, 0-2 2.
    // By hand: take 0-1 (1) and 2-3 (1), then a 2 to join them: 0-2 and 1-2 tie, and 0-2 comes
    // first (smaller "from"). Total 4, 3 edges. 3-0 (3) would make a loop.
    Graph g;
    for (int i = 0; i < 4; ++i) g.addNode();
    g.addTwoWayEdge(0, 1, 1);
    g.addTwoWayEdge(1, 2, 2);
    g.addTwoWayEdge(2, 3, 1);
    g.addTwoWayEdge(3, 0, 3);
    g.addTwoWayEdge(0, 2, 2);
    SpanningTreeProblem mst;                          // no stops, no pathfinder: still works
    ProblemResult r = mst.solve(g);
    assert(r.legs.empty() && r.totalCost == 4 && r.treeEdges.size() == 3);
    assert((r.treeEdges == std::vector<std::pair<NodeId, NodeId>>{{0, 1}, {2, 3}, {0, 2}}));
    assert(r.micros > 0);

    // The two directions cost different amounts (like grass -> mud 3, mud -> grass 1): the cheaper is kept
    Graph oneWayCost;
    oneWayCost.addNode();
    oneWayCost.addNode();
    oneWayCost.addEdge(0, 1, 3);
    oneWayCost.addEdge(1, 0, 1);
    r = mst.solve(oneWayCost);
    assert(r.totalCost == 1 && (r.treeEdges == std::vector<std::pair<NodeId, NodeId>>{{1, 0}}));

    // A blocked edge is left out: block 0-1 both ways, and the tree uses 1-2 instead (total 5)
    g.setEdgeBlocked(0, 1, true);
    g.setEdgeBlocked(1, 0, true);
    r = mst.solve(g);
    assert(r.totalCost == 5 && r.treeEdges.size() == 3);

    // A forest: two separate triangles and a lone node give 2 + 2 edges, 7 nodes - 3 pieces
    Graph forest;
    for (int i = 0; i < 7; ++i) forest.addNode();
    forest.addTwoWayEdge(0, 1, 1); forest.addTwoWayEdge(1, 2, 1); forest.addTwoWayEdge(2, 0, 1);
    forest.addTwoWayEdge(3, 4, 2); forest.addTwoWayEdge(4, 5, 2); forest.addTwoWayEdge(5, 3, 2);
    r = mst.solve(forest);
    assert(r.treeEdges.size() == 4 && r.totalCost == 6 && pieces(forest) == 3);
    assert(mst.solve(Graph{}).treeEdges.empty());     // an empty graph: an empty forest

    // Generated maps with walls, mud and water: edges = nodes - pieces (each wall is a piece)
    CaveGenerator cave;
    for (unsigned seed = 1; seed <= 10; ++seed) {
        Map map = cave.generate(30, 20, seed);
        map.set(5, 5, Terrain::Mud);
        map.set(6, 5, Terrain::Water);
        const GridGraph grid = map.toGraph();
        r = mst.solve(grid);
        assert(static_cast<int>(r.treeEdges.size()) == grid.nodeCount() - pieces(grid));
    }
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

    testTourSquare();
    testTourOneWay();
    testTourReturnMatters();
    testTourEdgeCases();
    testProblemFactory();
    testNearestNeighbor();
    testTourComparison();
    testUnionFind();
    testSpanningTree();
    testHeldKarp();

    std::cout << "test_problems: all passed\n";

    return 0;
}