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
    switch (method_) {
        case Method::BruteForce: return "Tour (exact)";
        case Method::HeldKarp:   return "Tour (Held-Karp)";
        default:                 return "Tour (nearest neighbor)";
    }
}

int TourProblem::maxStops() const {
    switch (method_) {
        case Method::BruteForce: return kMaxExactStops;
        case Method::HeldKarp:   return kMaxHeldKarpStops;
        default:                 return -1;                      // nearest neighbor: no limit
    }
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
    if (maxStops() >= 0 && static_cast<int>(stops_.size()) > maxStops())
        return result;                                            // too many to solve exactly

    const Table table = distanceTable(g);
    std::vector<int> order;
    switch (method_) {
        case Method::BruteForce: order = bruteForce(table); break;
        case Method::HeldKarp:   order = heldKarp(table); break;
        default:                 order = nearestNeighbor(table); break;
    }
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

// Held-Karp: the cheapest tour without trying every order. The start is position 0; the other
// stops are numbered 0 .. m-1 here (position k + 1 in the table), and a set of them is a bitmask.
//   best[mask][j] = the cheapest way to leave the start, visit exactly the stops in mask, and
//                   stand at stop j (which is in mask)
// Every order that ends at j with the same stops visited can only be continued the same ways, so
// only the cheapest needs keeping. That's m * m * 2^m steps instead of m! orders.
std::vector<int> TourProblem::heldKarp(const Table& t) {
    const int m = static_cast<int>(t.size()) - 1;                 // stops besides the start (>= 1 here)
    const int sets = 1 << m;
    std::vector<std::vector<Cost>> best(sets, std::vector<Cost>(m, kNoRoute));
    std::vector<std::vector<int>> parent(sets, std::vector<int>(m, -1));   // the stop before j
    for (int j = 0; j < m; ++j) best[1 << j][j] = t[0][j + 1];    // straight from the start

    // Grow each set by one stop. A mask is always smaller than mask + k, so it's finished first.
    for (int mask = 1; mask < sets; ++mask)
        for (int j = 0; j < m; ++j) {
            if (!(mask & (1 << j)) || best[mask][j] == kNoRoute) continue;
            for (int k = 0; k < m; ++k) {
                if (mask & (1 << k)) continue;
                ++ordersTried_;
                const Cost through = best[mask][j] + t[j + 1][k + 1];
                const int bigger = mask | (1 << k);
                if (through < best[bigger][k]) {
                    best[bigger][k] = through;
                    parent[bigger][k] = j;
                }
            }
        }

    // Close the loop: the cheapest last stop, then back to the start
    const int all = sets - 1;
    int last = -1;
    Cost bestCost = kNoRoute;
    for (int j = 0; j < m; ++j) {
        const Cost total = best[all][j] + t[j + 1][0];
        if (total < bestCost) {
            bestCost = total;
            last = j;
        }
    }
    if (last < 0) return {};                                      // no complete tour

    // Follow the parents back from the last stop, then turn the order round
    std::vector<int> order;
    for (int mask = all, j = last; j != -1;) {
        order.push_back(j + 1);
        const int before = parent[mask][j];
        mask &= ~(1 << j);
        j = before;
    }
    order.push_back(0);
    std::reverse(order.begin(), order.end());
    return order;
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
