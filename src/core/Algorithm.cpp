#include "Algorithm.h"
#include "Factory.h"
#include "Timer.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace pf {

// ---- Pathfinder base ----

NodeState Pathfinder::state(NodeId id) const {
    assert(id >= 0 && id < static_cast<int>(states_.size()));
    return states_[id];
}

Path Pathfinder::path() const { return path_; }

const RunStats& Pathfinder::stats() const { return stats_; }

void Pathfinder::reset(const Graph& g, NodeId start, NodeId goal) {
    graph_ = &g;
    start_ = start;
    goal_ = goal;
    states_.assign(g.nodeCount(), NodeState::Unvisited);
    parent_.assign(g.nodeCount(), -1);
    path_.clear();
    finished_ = false;
    stats_ = RunStats{};
}

bool Pathfinder::validEndpoints() const {
    int n = graph_->nodeCount();
    return start_ >= 0 && start_ < n && goal_ >= 0 && goal_ < n;
}

void Pathfinder::buildPath() {
    // Walk back from the goal to the start, then flip so the start comes first.
    path_.clear();
    for (NodeId n = goal_; n != -1; n = parent_[n]) path_.push_back(n);
    std::reverse(path_.begin(), path_.end());

    // pathCost is the sum of real edge weights, whatever the algorithm counts internally.
    Cost total = 0;
    for (std::size_t i = 0; i + 1 < path_.size(); ++i) {
        for (const Edge& e : graph_->neighbors(path_[i])) {
            if (e.to == path_[i + 1]) { total += e.weight; break; }
        }
    }
    stats_.pathCost = total;
    stats_.pathLength = static_cast<int>(path_.size()) - 1;   // edges, not nodes
    for (NodeId n : path_) states_[n] = NodeState::Path;
}

// ---- BFS ----

std::string BFS::name() const { return "BFS"; }

void BFS::start(const Graph& g, NodeId start, NodeId goal) {
    ScopedTimer timer(stats_.micros);
    reset(g, start, goal);
    frontier_ = std::queue<NodeId>();            // clear leftovers from an earlier run

    if (!validEndpoints()) { finished_ = true; return; }
    if (start == goal) {
        path_ = {start};
        finished_ = true;
        states_[start] = NodeState::Path;
        return;
    }
    states_[start] = NodeState::Frontier;
    frontier_.push(start);
}

bool BFS::step() {
    if (finished_) return false;
    ScopedTimer timer(stats_.micros);
    if (frontier_.empty()) { finished_ = true; return false; }

    NodeId current = frontier_.front();
    frontier_.pop();
    states_[current] = NodeState::Visited;
    ++stats_.nodesExpanded;

    // Stop when the goal is taken off the frontier, not when it is first seen.
    if (current == goal_) {
        buildPath();
        finished_ = true;
        return false;
    }

    for (const Edge& e : graph_->neighbors(current)) {
        // Nodes are marked Frontier when queued, so no node is queued twice
        // and the queue never holds stale entries.
        if (states_[e.to] == NodeState::Unvisited) {
            states_[e.to] = NodeState::Frontier;
            parent_[e.to] = current;
            frontier_.push(e.to);
        }
    }
    if (frontier_.empty()) finished_ = true;     // explored everything, goal unreachable
    return !finished_;
}

// ---- DFS ----

std::string DFS::name() const { return "DFS"; }

void DFS::start(const Graph& g, NodeId start, NodeId goal) {
    ScopedTimer timer(stats_.micros);
    reset(g, start, goal);
    frontier_ = std::stack<NodeId>();            // clear leftovers from an earlier run

    if (!validEndpoints()) { finished_ = true; return; }
    if (start == goal) {
        path_ = {start};
        finished_ = true;
        states_[start] = NodeState::Path;
        return;
    }
    states_[start] = NodeState::Frontier;
    frontier_.push(start);
}

bool DFS::step() {
    if (finished_) return false;
    ScopedTimer timer(stats_.micros);

    NodeId current = frontier_.top();            // never an old entry: see dropOldEntries()
    frontier_.pop();
    states_[current] = NodeState::Visited;
    ++stats_.nodesExpanded;

    // Stop when the goal is taken off the frontier, not when it is first seen.
    if (current == goal_) {
        buildPath();
        finished_ = true;
        return false;
    }

    // A waiting node is pushed again when it's reached from deeper down, so the search really
    // follows one branch to its end. Its parent changes to match, because the newest entry
    // is the one that comes off the stack first.
    for (const Edge& e : graph_->neighbors(current)) {
        if (states_[e.to] == NodeState::Visited) continue;
        states_[e.to] = NodeState::Frontier;
        parent_[e.to] = current;
        frontier_.push(e.to);
    }
    dropOldEntries();
    if (frontier_.empty()) finished_ = true;     // explored everything, goal unreachable
    return !finished_;
}

void DFS::dropOldEntries() {
    while (!frontier_.empty() && states_[frontier_.top()] == NodeState::Visited) frontier_.pop();
}

// ---- Dijkstra ----

std::string Dijkstra::name() const { return "Dijkstra"; }

void Dijkstra::start(const Graph& g, NodeId start, NodeId goal) {
    ScopedTimer timer(stats_.micros);
    reset(g, start, goal);
    frontier_ = decltype(frontier_)();           // clear leftovers from an earlier run
    dist_.assign(g.nodeCount(), std::numeric_limits<Cost>::infinity());

    if (!validEndpoints()) { finished_ = true; return; }
    if (start == goal) {
        path_ = {start};
        finished_ = true;
        states_[start] = NodeState::Path;
        return;
    }
    dist_[start] = 0;
    states_[start] = NodeState::Frontier;
    frontier_.push({priority(start), start});
}

bool Dijkstra::step() {
    if (finished_) return false;
    ScopedTimer timer(stats_.micros);

    NodeId current = frontier_.top().second;     // never an old entry: see dropOldEntries()
    frontier_.pop();
    states_[current] = NodeState::Visited;
    ++stats_.nodesExpanded;

    // Stop when the goal is taken off the frontier, not when it is first seen.
    if (current == goal_) {
        buildPath();
        finished_ = true;
        return false;
    }

    for (const Edge& e : graph_->neighbors(current)) {
        if (states_[e.to] == NodeState::Visited) continue;
        Cost through = dist_[current] + e.weight;
        if (through < dist_[e.to]) {
            dist_[e.to] = through;
            parent_[e.to] = current;
            states_[e.to] = NodeState::Frontier;
            frontier_.push({priority(e.to), e.to});
        }
    }
    dropOldEntries();
    if (frontier_.empty()) finished_ = true;     // explored everything, goal unreachable
    return !finished_;
}

Cost Dijkstra::priority(NodeId id) const { return dist_[id]; }

// A node is queued again when a cheaper route to it turns up, and its old entry stays behind.
// Dropping old entries here, not at the start of step(), means step() only returns true when
// there is still a node to expand.
void Dijkstra::dropOldEntries() {
    while (!frontier_.empty() && states_[frontier_.top().second] == NodeState::Visited) frontier_.pop();
}

// ---- A* ----

std::string AStar::name() const { return "A*"; }

void AStar::setWeight(float w) { weight_ = std::max(0.0f, w); }

// Positions are in meters, but on E's road maps edge weights are seconds. Distance divided by
// the top speed is the fastest the rest of the trip could possibly take, so it never
// overestimates, and A* still finds the cheapest route.
void AStar::setHeuristicScale(float s) { scale_ = std::max(0.0f, s); }

Cost AStar::priority(NodeId id) const { return dist_[id] + weight_ * heuristic(id); }

Cost AStar::heuristic(NodeId id) const {
    const Node& a = graph_->node(id);
    const Node& b = graph_->node(goal_);
    return scale_ * std::hypot(a.x - b.x, a.y - b.y);
}

// ---- Greedy ----

std::string GreedyBestFirst::name() const { return "Greedy"; }

Cost GreedyBestFirst::priority(NodeId id) const { return heuristic(id); }

// ---- Factory ----

// Built once, the first time it's needed. Adding an algorithm means adding one line here.
static const Factory<Pathfinder>& algorithms() {
    static const Factory<Pathfinder> factory = [] {
        Factory<Pathfinder> f;
        f.add("A*", [] { return std::make_unique<AStar>(); });
        f.add("BFS", [] { return std::make_unique<BFS>(); });
        f.add("DFS", [] { return std::make_unique<DFS>(); });
        f.add("Dijkstra", [] { return std::make_unique<Dijkstra>(); });
        f.add("Greedy", [] { return std::make_unique<GreedyBestFirst>(); });
        return f;
    }();
    return factory;
}

std::unique_ptr<Pathfinder> PathfinderFactory::create(const std::string& name) { return algorithms().create(name); }

std::vector<std::string> PathfinderFactory::names() { return algorithms().names(); }

}