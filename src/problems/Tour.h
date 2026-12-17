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
        HeldKarp,                                                 // W4  cheapest, like BruteForce, but by
                                                                  //     sets of stops: up to 16 stops
    };
    // The exact tour tries every order, (stops - 1)! of them, so it stops at 9 stops (start and
    // repeated stops count). Nearest neighbor has no limit. With BFS, DFS, Greedy or weighted A* the legs may not be the cheapest
    // routes, so the tour isn't guaranteed cheapest either.
    static constexpr int kMaxExactStops = 9;
    static constexpr int kMaxHeldKarpStops = 16;                  // W4  about 15 * 15 * 2^15 = 7.4 million steps
    explicit TourProblem(Method m);
    std::string name() const override;
    ProblemResult solve(const Graph& g) override;
    int maxStops() const override;                                // W4  9 (exact), 16 (Held-Karp), -1 (nearest neighbor)
    // From the last solve (tests, report): orders tried (exact), or steps checked (Held-Karp)
    long long ordersTried() const { return ordersTried_; }
private:
    using Table = std::vector<std::vector<Cost>>;                 // cost between every pair of stops
    ProblemResult route(const Graph& g);                          // the solve itself; solve() times it
    Table distanceTable(const Graph& g);                          // unreachable = infinity; fills paths_
    std::vector<int> bruteForce(const Table& t);                  // positions in stops_, start first;
                                                                  // empty if no complete tour exists
    std::vector<int> nearestNeighbor(const Table& t);             // W3  same format; empty if it gets stuck
    std::vector<int> heldKarp(const Table& t);                    // W4  same format; empty if no complete tour
    Method method_;
    std::vector<std::vector<Path>> paths_;                        // paths_[i][j] = route from stop i to j
    long long ordersTried_ = 0;
};

}
