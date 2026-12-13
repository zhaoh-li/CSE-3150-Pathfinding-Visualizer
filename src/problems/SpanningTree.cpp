#include "SpanningTree.h"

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

}
