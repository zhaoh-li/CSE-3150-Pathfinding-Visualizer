#pragma once
#include "Graph.h"
#include "MinHeap.h"
#include "RunStats.h"
#include <functional>
#include <memory>
#include <queue>
#include <stack>
#include <string>
#include <vector>

namespace pf {

enum class NodeState { Unvisited, Frontier, Visited, Path };        // W1

// Base class for every algorithm. Follows "Rules every search follows" in TODO_A.md (team plan).
class Pathfinder {                                                   // W1
public:
    virtual ~Pathfinder() = default;
    virtual std::string name() const = 0;
    virtual void start(const Graph& g, NodeId start, NodeId goal) = 0;  // resets everything
    virtual bool step() = 0;                                           // one node; false once finished
    virtual void setWeight(float) {}                                   // W2  only A* uses it
    virtual void setHeuristicScale(float) {}                           // W3  only A* (and Greedy) use it
    NodeState state(NodeId id) const;
    Path path() const;
    const RunStats& stats() const;
protected:
    void reset(const Graph& g, NodeId start, NodeId goal);
    bool validEndpoints() const;                                       // are start_ and goal_ real nodes?
    void buildPath();                                                  // follows parent_ back from the goal
    const Graph* graph_ = nullptr;
    NodeId start_ = -1, goal_ = -1;
    std::vector<NodeState> states_;
    std::vector<NodeId> parent_;
    Path path_;                                                        // empty until the search finishes
    bool finished_ = false;                                            // step() returns false once true
    RunStats stats_;
};

class BFS : public Pathfinder {                                        // W1
public:
    std::string name() const override;
    void start(const Graph& g, NodeId start, NodeId goal) override;
    bool step() override;
private:
    std::queue<NodeId> frontier_;
};

class DFS : public Pathfinder {                                        // W2
public:
    std::string name() const override;
    void start(const Graph& g, NodeId start, NodeId goal) override;
    bool step() override;
private:
    void dropOldEntries();                       // removes stack entries of visited nodes
    std::stack<NodeId> frontier_;
};

class Dijkstra : public Pathfinder {                                   // W1
public:
    std::string name() const override;
    void start(const Graph& g, NodeId start, NodeId goal) override;
    bool step() override;
protected:
    virtual Cost priority(NodeId id) const;                            // W2  returns dist_[id]; A* overrides it
    void dropOldEntries();                                             // W2  removes queue entries of visited nodes
    std::vector<Cost> dist_;
    MinHeap<std::pair<Cost, NodeId>> frontier_;                         // W3  was std::priority_queue with std::greater<>
};

class AStar : public Dijkstra {                                        // W2
public:
    std::string name() const override;
    void setWeight(float w) override;            // 0 = Dijkstra, 1 = A*, large = greedy-like
    void setHeuristicScale(float s) override;    // W3  road maps in seconds: 1 / top speed in m/s
protected:
    Cost priority(NodeId id) const override;     // dist_[id] + weight_ * heuristic(id)
    Cost heuristic(NodeId id) const;             // straight-line distance to the goal, times scale_
    float weight_ = 1.0f;
    float scale_ = 1.0f;                         // W3
};

class GreedyBestFirst : public AStar {                                 // W2
public:
    std::string name() const override;
protected:
    Cost priority(NodeId id) const override;     // heuristic only, so the cost so far is ignored
};

// Dijkstra from both ends at once: forward from the start, backward from the goal over the
// edges coming IN to each node, so one-way roads are followed the right way round.
// Stops when the two frontiers prove no cheaper meeting is left (see step()), not when the
// goal leaves the frontier. Weight and heuristic scale do nothing.
class Bidirectional : public Pathfinder {                              // W4 (stretch)
public:
    std::string name() const override;
    void start(const Graph& g, NodeId start, NodeId goal) override;   // also builds incoming_
    bool step() override;                                              // one node, from the cheaper side
private:
    using Frontier = MinHeap<std::pair<Cost, NodeId>>;
    void reach(NodeId id);                       // marks a newly reached node and checks for a meeting
    bool shouldStop();                           // drops old entries, then: is the best route proven?
    void finish();                               // joins the two halves into path_, or leaves it empty
    std::vector<std::vector<Edge>> incoming_;    // incoming_[v] = edges u -> v, stored as {u, weight}
    std::vector<Cost> distF_, distB_;            // cheapest known cost from the start / to the goal
    std::vector<bool> doneF_, doneB_;            // expanded by the forward / backward search
    std::vector<NodeId> parentB_;                // next node toward the goal (forward parents use parent_)
    Frontier frontierF_, frontierB_;
    Cost best_ = 0;                              // cheapest start -> goal cost seen so far
    NodeId meet_ = -1;                           // where that route crosses; -1 = none yet
};

// Keeps these two functions all project long. W3: built on Factory<Pathfinder> inside Algorithm.cpp
class PathfinderFactory {                                              // W1
public:
    static std::unique_ptr<Pathfinder> create(const std::string& name);   // nullptr if unknown
    static std::vector<std::string> names();                              // sorted; W1: BFS, Dijkstra; W2: + A*, DFS, Greedy; W4: + Bidirectional
};

}
