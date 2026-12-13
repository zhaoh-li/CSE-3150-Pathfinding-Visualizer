#include "Graph.h"
#include <algorithm>
#include <cassert>

namespace pf {

NodeId Graph::addNode(float x, float y) {
    NodeId id = static_cast<NodeId>(nodes_.size());
    nodes_.push_back({id, x, y});
    adj_.emplace_back();
    return id;
}

void Graph::addEdge(NodeId from, NodeId to, Cost w) {
    assert(from >= 0 && from < nodeCount());
    assert(to >= 0 && to < nodeCount());
    assert(!isEdgeBlocked(from, to));             // re-adding a blocked road would leave two copies
    if (w <= 0) return;

    for (Edge& e : adj_[from]) {
        if (e.to == to) {
            if (w < e.weight) e.weight = w;
            return;
        }
    }
    adj_[from].push_back({to, w});
}

void Graph::addTwoWayEdge(NodeId a, NodeId b, Cost w) {
    addEdge(a, b, w);
    addEdge(b, a, w);
}

const Node& Graph::node(NodeId id) const {
    assert(id >= 0 && id < nodeCount());
    return nodes_[id];
}

const std::vector<Edge>& Graph::neighbors(NodeId id) const {
    assert(id >= 0 && id < nodeCount());
    return adj_[id];
}

int Graph::nodeCount() const { return static_cast<int>(nodes_.size()); }

// A blocked edge is moved out of adj_ into blocked_, so no search ever sees it and none of
// them needs a check. Its weight is kept, and unblocking moves it back.
void Graph::setEdgeBlocked(NodeId from, NodeId to, bool blocked) {
    assert(from >= 0 && from < nodeCount());
    assert(to >= 0 && to < nodeCount());
    if (blocked) {
        std::vector<Edge>& out = adj_[from];
        const auto it = std::find_if(out.begin(), out.end(), [to](const Edge& e) { return e.to == to; });
        if (it == out.end()) return;              // no such open edge: missing, or already blocked
        blocked_.push_back({from, *it});
        out.erase(it);
    } else {
        const auto it = std::find_if(blocked_.begin(), blocked_.end(), [from, to](const std::pair<NodeId, Edge>& b) {
            return b.first == from && b.second.to == to;
        });
        if (it == blocked_.end()) return;         // not blocked: nothing to do
        adj_[from].push_back(it->second);         // back at the end of the list, same weight
        blocked_.erase(it);
    }
}

bool Graph::isEdgeBlocked(NodeId from, NodeId to) const {
    return std::any_of(blocked_.begin(), blocked_.end(), [from, to](const std::pair<NodeId, Edge>& b) {
        return b.first == from && b.second.to == to;
    });
}

const std::vector<std::pair<NodeId, Edge>>& Graph::blockedEdges() const { return blocked_; }

GridGraph::GridGraph(int width, int height) : width_(width), height_(height) {
    assert(width >= 0 && height >= 0);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            addNode(static_cast<float>(x), static_cast<float>(y));
}

NodeId GridGraph::id(int x, int y) const {
    assert(x >= 0 && x < width_ && y >= 0 && y < height_);
    return y * width_ + x;
}

std::pair<int, int> GridGraph::cell(NodeId id) const {
    assert(id >= 0 && id < width_ * height_);
    return {id % width_, id / width_};
}

int GridGraph::width() const { return width_; }
int GridGraph::height() const { return height_; }

}