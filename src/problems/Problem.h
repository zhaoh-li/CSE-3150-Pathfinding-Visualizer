#pragma once
#include "core/Algorithm.h"
#include "core/Factory.h"     // W3
#include <memory>
#include <string>
#include <utility>            // W3
#include <vector>

namespace pf {

// What every mode returns; C draws it. Plain data, no graphics.
struct ProblemResult {
    std::vector<Path> legs;                            // W1  one path per leg, in visiting order
    Cost   totalCost = 0;                              // W1
    double micros = 0;                                 // W2  the whole solve, every search included
    std::vector<NodeId> stopOrder;                     // W2  stops in visiting order, start first,
                                                       //     the return to the start not repeated
    std::vector<std::pair<NodeId, NodeId>> treeEdges;  // W3  MST only: the edges (from, to) it kept
};

// Base class for every mode. Modes solve all at once; only C's plain shortest path animates.
class Problem {                                                   // W1
public:
    virtual ~Problem() = default;
    virtual std::string name() const = 0;
    void setStops(std::vector<NodeId> stops);                     // stops[0] = start
    void setPathfinder(std::unique_ptr<Pathfinder> pf);           // takes ownership; C gives each problem its own
    virtual ProblemResult solve(const Graph& g) = 0;
    // W4: the most stops solve() accepts (start and repeats count), or -1 for no limit. Above it,
    // solve() gives the empty result, so C checks this first and shows a message instead.
    virtual int maxStops() const { return -1; }
protected:
    std::vector<NodeId> stops_;
    std::unique_ptr<Pathfinder> pf_;
};

// Visits the stops in the given order
class WaypointProblem : public Problem {                          // W1
public:
    std::string name() const override;
    ProblemResult solve(const Graph& g) override;
private:
    ProblemResult route(const Graph& g);                          // W2  the solve itself; solve() times it
};

// Every mode by name, for C's menu. Built once, the first time it's used.          // W3
// Names come out sorted; create() gives a fresh problem with no stops and no pathfinder.
const Factory<Problem>& problemFactory();

}
