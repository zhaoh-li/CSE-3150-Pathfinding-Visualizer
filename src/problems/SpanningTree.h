#pragma once
#include "Problem.h"
#include <vector>

namespace pf {

// Keeps track of which nodes are already joined, for Kruskal's MST (W3).
// Each set is a tree of parent links; the node at the top (its own parent) names the set.
class UnionFind {
public:
    explicit UnionFind(int n);                        // n separate sets, 0 .. n-1
    NodeId find(NodeId x);                            // the set's root, with path compression
    bool   unite(NodeId a, NodeId b);                 // false if already joined
private:
    std::vector<NodeId> parent_;
    std::vector<int> rank_;                           // an upper bound on each root's tree height
};

}
