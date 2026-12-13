#include "Tour.h"
#include "core/FindPath.h"
#include "core/Timer.h"

#include <algorithm>
#include <limits>
#include <numeric>

namespace pf {

namespace {
constexpr Cost kNoRoute = std::numeric_limits<Cost>::infinity();
}

TourProblem::TourProblem(Method m) : method_(m) {}

std::string TourProblem::name() const {
    return method_ == Method::BruteForce ? "Tour (exact)" : "Tour (nearest neighbor)";
}

ProblemResult TourProblem::solve(const Graph& g) {
    ProblemResult result;
    const double micros = timeIt([&] { result = route(g); });
    result.micros = micros;
    return result;
}

ProblemResult TourProblem::route(const Graph& g) {
    ordersTried_ = 0;
    ProblemResult result;
    if (!pf_ || stops_.empty()) return result;                    // nothing to do: empty result

    if (stops_.size() == 1) {                                     // just the start, cost 0
        result.legs.push_back(Path{stops_[0]});
        result.stopOrder = stops_;
        return result;
    }
    if (method_ == Method::BruteForce && static_cast<int>(stops_.size()) > kMaxExactStops)
        return result;                                            // too many orders to try

    const Table table = distanceTable(g);
    const std::vector<int> order = method_ == Method::BruteForce ? bruteForce(table) : nearestNeighbor(table);
    if (order.empty()) return result;                             // some stop can't be reached

    // Stitch the saved routes together in the best order, ending with the trip back to the start
    const std::size_t n = order.size();
    for (std::size_t i = 0; i < n; ++i) {
        const int from = order[i], to = order[(i + 1) % n];
        result.legs.push_back(paths_[from][to]);
        result.totalCost += table[from][to];
        result.stopOrder.push_back(stops_[from]);
    }
    return result;
}

// Searches between every pair of stops, both ways: the two directions can cost different
// amounts, because each step costs the terrain being entered.
TourProblem::Table TourProblem::distanceTable(const Graph& g) {
    const std::size_t n = stops_.size();
    Table table(n, std::vector<Cost>(n, kNoRoute));
    paths_.assign(n, std::vector<Path>(n));
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            if (i == j) {
                table[i][j] = 0;
                paths_[i][j] = Path{stops_[i]};
                continue;
            }
            Path path = findPath(*pf_, g, stops_[i], stops_[j]);
            if (path.empty()) continue;                           // no route: stays infinity
            table[i][j] = pf_->stats().pathCost;                  // read before the next search
            paths_[i][j] = std::move(path);
        }
    }
    return table;
}

// The start (position 0) stays first; next_permutation walks through every order of the rest.
std::vector<int> TourProblem::bruteForce(const Table& t) {
    std::vector<int> order(t.size());
    std::iota(order.begin(), order.end(), 0);                     // 0, 1, 2, ... = the given order
    std::vector<int> best;
    Cost bestCost = kNoRoute;
    do {
        ++ordersTried_;
        Cost total = 0;
        for (std::size_t i = 0; i + 1 < order.size(); ++i) total += t[order[i]][order[i + 1]];
        total += t[order.back()][order.front()];                  // back to the start
        if (total < bestCost) {                                   // a tour with no route is infinity
            bestCost = total;
            best = order;
        }
    } while (std::next_permutation(order.begin() + 1, order.end()));
    return best;
}

// Greedy: from the start, always go to the cheapest stop not visited yet (on a tie, the one given
// first), then back to the start. About n * n look-ups instead of (n - 1)! orders, but an early
// cheap step can force an expensive one later, so the tour isn't always the cheapest.
std::vector<int> TourProblem::nearestNeighbor(const Table& t) {
    const int n = static_cast<int>(t.size());
    std::vector<bool> visited(n, false);
    std::vector<int> order{0};
    visited[0] = true;
    for (int step = 1; step < n; ++step) {
        const int from = order.back();
        int next = -1;
        for (int j = 0; j < n; ++j)
            if (!visited[j] && t[from][j] != kNoRoute && (next == -1 || t[from][j] < t[from][next])) next = j;
        if (next == -1) return {};                                // stuck: no unvisited stop can be reached
        visited[next] = true;
        order.push_back(next);
    }
    if (t[order.back()][0] == kNoRoute) return {};                // can't get back to the start
    return order;
}

}
