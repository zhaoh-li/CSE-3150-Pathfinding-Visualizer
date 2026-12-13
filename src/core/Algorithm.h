#pragma once
#include "Graph.h"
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
    std::priority_queue<std::pair<Cost, NodeId>,
                        std::vector<std::pair<Cost, NodeId>>,
                        std::greater<>> frontier_;
};

class AStar : public Dijkstra {                                        // W2
public:
    std::string name() const override;
    void setWeight(float w) override;            // 0 = Dijkstra, 1 = A*, large = greedy-like
protected:
    Cost priority(NodeId id) const override;     // dist_[id] + weight_ * heuristic(id)
    Cost heuristic(NodeId id) const;             // straight-line distance to the goal
    float weight_ = 1.0f;
};

class GreedyBestFirst : public AStar {                                 // W2
public:
    std::string name() const override;
protected:
    Cost priority(NodeId id) const override;     // heuristic only, so the cost so far is ignored
};

// Keeps these two functions all project long. W3: built on Factory<Pathfinder> inside Algorithm.cpp
class PathfinderFactory {                                              // W1
public:
    static std::unique_ptr<Pathfinder> create(const std::string& name);   // nullptr if unknown
    static std::vector<std::string> names();                              // sorted; W1: BFS, Dijkstra; W2: + A*, DFS, Greedy
};

}
