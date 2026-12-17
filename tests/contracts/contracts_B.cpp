// Owner: B. Put an assert here for each promise of yours in Interfaces.md (team plan),
// in the week that function lands. Keep the asserts in this function only.
#include "Contracts.h"
#include "core/Algorithm.h"
#include "problems/Problem.h"
#include "problems/Tour.h"
#include "problems/SpanningTree.h"

#include <algorithm>
#include <cassert>
#include <memory>
#include <string>
#include <vector>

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

    // W2: a tour's last leg returns to the start, and its total is the sum of its legs
    TourProblem tour(TourProblem::Method::BruteForce);
    tour.setPathfinder(std::make_unique<Dijkstra>());
    tour.setStops({0, 2, 1});
    ProblemResult t = tour.solve(g);
    assert(!t.legs.empty() && t.legs.front().front() == 0 && t.legs.back().back() == 0);
    assert(t.totalCost == 6);                                // 0-1-2 costs 3, and back again

    // W3: every name in problemFactory() can be created and reports that name; names are sorted
    {
        const std::vector<std::string> names = problemFactory().names();
        assert(!names.empty() && std::is_sorted(names.begin(), names.end()));
        for (const std::string& name : names) {
            std::unique_ptr<Problem> made = problemFactory().create(name);
            assert(made && made->name() == name);
        }
        assert(problemFactory().create("No such mode") == nullptr);
    }

    // W4: maxStops() is the most stops solve() accepts (-1 = no limit); above it, the empty
    // result. "Tour (Held-Karp)" costs the same as "Tour (exact)" whenever both can solve it.
    {
        for (const std::string& name : problemFactory().names()) {
            std::unique_ptr<Problem> p = problemFactory().create(name);
            const int limit = p->maxStops();
            assert(limit == -1 || limit >= 2);
            if (name == "Tour (exact)") assert(limit == TourProblem::kMaxExactStops);
            if (name == "Tour (Held-Karp)") assert(limit == TourProblem::kMaxHeldKarpStops);
        }
        Graph t;
        for (int i = 0; i < 4; ++i) t.addNode();             // S-A 6, A-B 6, B-C 5, S-C 5, S-B 5
        t.addTwoWayEdge(0, 1, 6);
        t.addTwoWayEdge(1, 2, 6);
        t.addTwoWayEdge(2, 3, 5);
        t.addTwoWayEdge(0, 3, 5);
        t.addTwoWayEdge(0, 2, 5);
        std::unique_ptr<Problem> hk = problemFactory().create("Tour (Held-Karp)");
        std::unique_ptr<Problem> exact = problemFactory().create("Tour (exact)");
        for (Problem* p : {hk.get(), exact.get()}) {
            p->setPathfinder(std::make_unique<Dijkstra>());
            p->setStops({0, 2, 3, 1});
        }
        const ProblemResult h = hk->solve(t), e = exact->solve(t);
        assert(!h.legs.empty() && h.totalCost == e.totalCost && h.totalCost == 22);
        std::vector<NodeId> tooMany(TourProblem::kMaxHeldKarpStops + 1, 0);
        hk->setStops(tooMany);
        assert(hk->solve(t).legs.empty());
    }

    // W3: the nearest-neighbor tour ends at the start, its total is the sum of its legs, and it's
    // never cheaper than the exact tour
    {
        TourProblem nn(TourProblem::Method::NearestNeighbor), exact(TourProblem::Method::BruteForce);
        for (TourProblem* tp : {&nn, &exact}) {
            tp->setPathfinder(std::make_unique<Dijkstra>());
            tp->setStops({0, 2, 1});
        }
        ProblemResult a = nn.solve(g), b = exact.solve(g);
        assert(!a.legs.empty() && a.legs.back().back() == 0 && a.totalCost == 6);
        assert(a.totalCost >= b.totalCost);
    }

    // W3: UnionFind: unite joins two sets once (false the second time), and joins carry over
    {
        UnionFind uf(4);
        assert(uf.unite(0, 1) && uf.unite(1, 2) && !uf.unite(2, 0));
        assert(uf.find(0) == uf.find(2) && uf.find(3) != uf.find(0));
        assert(uf.unite(3, 2) && uf.find(3) == uf.find(0));  // 2 isn't a root: whole sets join
    }

    // W3: MST never fails, keeps legs empty, puts its edges in treeEdges, and totalCost is the sum
    // of the tree's edge weights; a forest has (nodes - pieces) edges
    {
        Graph f;
        for (int i = 0; i < 5; ++i) f.addNode();             // 0-1-2 joined, 3-4 joined: 2 pieces
        f.addTwoWayEdge(0, 1, 2);
        f.addTwoWayEdge(1, 2, 3);
        f.addTwoWayEdge(0, 2, 4);
        f.addTwoWayEdge(3, 4, 1);
        SpanningTreeProblem mst;
        ProblemResult m = mst.solve(f);
        assert(m.legs.empty() && m.treeEdges.size() == 3 && m.totalCost == 6);
    }
}
}
