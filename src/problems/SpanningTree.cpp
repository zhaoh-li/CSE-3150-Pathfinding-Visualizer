#include "SpanningTree.h"
#include "core/Timer.h"

#include <algorithm>

#include <cassert>
#include <numeric>
#include <utility>

namespace pf {

UnionFind::UnionFind(int n) : parent_(n), rank_(n, 0) {
    assert(n >= 0);
    std::iota(parent_.begin(), parent_.end(), 0);     // everyone starts as their own root
}

// Path compression: once the root is known, point every node on the way straight at it, so the
// next find from any of them takes one step. Done with two loops instead of recursion, so a long
// chain can't overflow the call stack.
NodeId UnionFind::find(NodeId x) {
    assert(x >= 0 && x < static_cast<NodeId>(parent_.size()));
    NodeId root = x;
    while (parent_[root] != root) root = parent_[root];
    while (parent_[x] != root) {
        const NodeId next = parent_[x];
        parent_[x] = root;
        x = next;
    }
    return root;
}

// Union by rank: the shorter tree goes under the taller one, so trees stay flat
bool UnionFind::unite(NodeId a, NodeId b) {
    NodeId ra = find(a), rb = find(b);
    if (ra == rb) return false;                       // already in the same set
    if (rank_[ra] < rank_[rb]) std::swap(ra, rb);
    parent_[rb] = ra;
    if (rank_[ra] == rank_[rb]) ++rank_[ra];
    return true;
}

std::string SpanningTreeProblem::name() const { return "MST"; }

ProblemResult SpanningTreeProblem::solve(const Graph& g) {
    ProblemResult result;
    const double micros = timeIt([&] { result = build(g); });
    result.micros = micros;
    return result;
}

// Kruskal: take edges from cheapest to most expensive, and keep each one that joins two
// pieces not joined yet. UnionFind answers "already joined?" in about one step.
ProblemResult SpanningTreeProblem::build(const Graph& g) {
    struct WeightedEdge { NodeId from, to; Cost weight; };
    std::vector<WeightedEdge> edges;
    for (NodeId id = 0; id < g.nodeCount(); ++id)
        for (const Edge& e : g.neighbors(id)) edges.push_back({id, e.to, e.weight});

    // Cheapest first; ties in a fixed order so the tree is always the same. Both directions of a
    // pair are in the list, and the cheaper one comes first, so it's the one kept: the other is
    // then "already joined".
    std::sort(edges.begin(), edges.end(), [](const WeightedEdge& a, const WeightedEdge& b) {
        if (a.weight != b.weight) return a.weight < b.weight;
        if (a.from != b.from) return a.from < b.from;
        return a.to < b.to;
    });

    ProblemResult result;
    UnionFind joined(g.nodeCount());
    for (const WeightedEdge& e : edges) {
        if (!joined.unite(e.from, e.to)) continue;    // would make a loop
        result.treeEdges.push_back({e.from, e.to});
        result.totalCost += e.weight;
    }
    return result;
}

}
