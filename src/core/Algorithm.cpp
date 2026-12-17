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

// ---- Bidirectional ----

std::string Bidirectional::name() const { return "Bidirectional"; }

void Bidirectional::start(const Graph& g, NodeId start, NodeId goal) {
    ScopedTimer timer(stats_.micros);
    reset(g, start, goal);
    const int n = g.nodeCount();
    const Cost inf = std::numeric_limits<Cost>::infinity();
    distF_.assign(n, inf);
    distB_.assign(n, inf);
    doneF_.assign(n, false);
    doneB_.assign(n, false);
    parentB_.assign(n, -1);
    frontierF_ = Frontier();                     // clear leftovers from an earlier run
    frontierB_ = Frontier();
    best_ = inf;
    meet_ = -1;
    incoming_.assign(n, {});

    if (!validEndpoints()) { finished_ = true; return; }
    if (start == goal) {
        path_ = {start};
        finished_ = true;
        states_[start] = NodeState::Path;
        return;
    }
    // The backward search needs the edges coming IN to each node. Graph only stores outgoing
    // ones, so turn them round once. Blocked edges aren't in neighbors(), so they stay out.
    for (NodeId u = 0; u < n; ++u)
        for (const Edge& e : g.neighbors(u)) incoming_[e.to].push_back(Edge{u, e.weight});

    distF_[start] = 0;
    distB_[goal] = 0;
    frontierF_.push({0, start});
    frontierB_.push({0, goal});
    reach(start);
    reach(goal);
}

bool Bidirectional::step() {
    if (finished_) return false;
    ScopedTimer timer(stats_.micros);

    // Expand from the side whose cheapest waiting node is cheaper (forward on a tie)
    const bool forward = frontierF_.top().first <= frontierB_.top().first;
    Frontier& frontier = forward ? frontierF_ : frontierB_;
    const NodeId current = frontier.top().second;
    frontier.pop();
    (forward ? doneF_ : doneB_)[current] = true;
    states_[current] = NodeState::Visited;
    ++stats_.nodesExpanded;

    // Forward follows edges out of the node; backward follows edges into it
    const std::vector<Edge>& edges = forward ? graph_->neighbors(current) : incoming_[current];
    std::vector<Cost>& dist = forward ? distF_ : distB_;
    std::vector<bool>& done = forward ? doneF_ : doneB_;
    std::vector<NodeId>& parent = forward ? parent_ : parentB_;
    for (const Edge& e : edges) {
        if (done[e.to]) continue;
        const Cost through = dist[current] + e.weight;
        if (through < dist[e.to]) {
            dist[e.to] = through;
            parent[e.to] = current;
            frontier.push({through, e.to});
            reach(e.to);
        }
    }
    if (shouldStop()) finish();
    return !finished_;
}

void Bidirectional::reach(NodeId id) {
    if (states_[id] != NodeState::Visited) states_[id] = NodeState::Frontier;
    // Both sides know a way through this node: start -> id -> goal is a whole route
    const Cost total = distF_[id] + distB_[id];
    if (total < best_) {
        best_ = total;
        meet_ = id;
    }
}

// Every route not seen yet goes through a node still waiting on both sides, so it costs at
// least top(forward) + top(backward). Once that's no cheaper than the best route seen, the
// best route is the cheapest. A side with nothing left has explored everything it can reach,
// so the best route seen (or none) is final then too.
bool Bidirectional::shouldStop() {
    for (Frontier* f : {&frontierF_, &frontierB_}) {
        const std::vector<bool>& done = (f == &frontierF_) ? doneF_ : doneB_;
        while (!f->empty() && done[f->top().second]) f->pop();   // old entries of expanded nodes
    }
    if (frontierF_.empty() || frontierB_.empty()) return true;
    return frontierF_.top().first + frontierB_.top().first >= best_;
}

// Make parent_ run start -> meet -> goal, so the base class can build the path and its stats
void Bidirectional::finish() {
    finished_ = true;
    if (meet_ < 0) return;                       // the two sides never met: no route
    for (NodeId n = meet_; parentB_[n] != -1; n = parentB_[n]) parent_[parentB_[n]] = n;
    buildPath();
}

// ---- Factory ----

// Built once, the first time it's needed. Adding an algorithm means adding one line here.
static const Factory<Pathfinder>& algorithms() {
    static const Factory<Pathfinder> factory = [] {
        Factory<Pathfinder> f;
        f.add("A*", [] { return std::make_unique<AStar>(); });
        f.add("BFS", [] { return std::make_unique<BFS>(); });
        f.add("Bidirectional", [] { return std::make_unique<Bidirectional>(); });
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