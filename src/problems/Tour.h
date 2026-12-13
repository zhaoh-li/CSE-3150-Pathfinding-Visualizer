#pragma once
#include "Problem.h"
#include <vector>

namespace pf {

// Visit every stop in the cheapest order, then return to the start
class TourProblem : public Problem {                              // W2
public:
    enum class Method {
        BruteForce,                                               // W2  every order: cheapest, but slow
        NearestNeighbor,                                          // W3  always the cheapest next stop: fast,
                                                                  //     not always cheapest, no stop limit
    };
    // The exact tour tries every order, (stops - 1)! of them, so it stops at 9 stops (start and
    // repeated stops count). Nearest neighbor has no limit. With BFS, DFS, Greedy or weighted A* the legs may not be the cheapest
    // routes, so the tour isn't guaranteed cheapest either.
    static constexpr int kMaxExactStops = 9;
    explicit TourProblem(Method m);
    std::string name() const override;
    ProblemResult solve(const Graph& g) override;
    long long ordersTried() const { return ordersTried_; }      // from the last solve (tests, report)
private:
    using Table = std::vector<std::vector<Cost>>;                 // cost between every pair of stops
    ProblemResult route(const Graph& g);                          // the solve itself; solve() times it
    Table distanceTable(const Graph& g);                          // unreachable = infinity; fills paths_
    std::vector<int> bruteForce(const Table& t);                  // positions in stops_, start first;
                                                                  // empty if no complete tour exists
    std::vector<int> nearestNeighbor(const Table& t);             // W3  same format; empty if it gets stuck
    Method method_;
    std::vector<std::vector<Path>> paths_;                        // paths_[i][j] = route from stop i to j
    long long ordersTried_ = 0;
};

}
