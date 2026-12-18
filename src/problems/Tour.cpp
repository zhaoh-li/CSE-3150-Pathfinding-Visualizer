#include "Tour.h"
#include "core/FindPath.h"
#include <algorithm>
#include <numeric>
#include <utility>

namespace pf {

std::string TourProblem::name() const {
    return "Tour (exact)";
}

// Calculate paths between every pair of stops
std::vector<std::vector<TourProblem::Route>>
TourProblem::distanceTable(const Graph& g) {
    std::size_t n = stops_.size();

    std::vector<std::vector<Route>> table(
        n, std::vector<Route>(n)
    );

    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {

            // Same stop
            if (stops_[i] == stops_[j]) {
                table[i][j].path = Path{stops_[i]};
                continue;
            }

            Path path = findPath(*pf_, g, stops_[i], stops_[j]);

            if (!path.empty()) {
                table[i][j].cost = pf_->stats().pathCost;
                table[i][j].path = std::move(path);
            }
        }
    }

    return table;
}

ProblemResult TourProblem::solve(const Graph& g) {
    ProblemResult result;

    // No pathfinder or stops
    if (!pf_ || stops_.empty()) {
        return result;
    }

    // Only one stop
    if (stops_.size() == 1) {
        result.legs.push_back(Path{stops_[0]});
        return result;
    }

    auto table = distanceTable(g);

    // Keep the first stop fixed
    std::vector<std::size_t> order(stops_.size() - 1);
    std::iota(order.begin(), order.end(), 1);

    std::vector<std::size_t> bestOrder;
    Cost bestCost = 0;
    bool found = false;

    // Check every possible visiting order
    do {
        Cost total = 0;
        std::size_t current = 0;
        bool valid = true;

        for (std::size_t next : order) {
            if (table[current][next].path.empty()) {
                valid = false;
                break;
            }

            total += table[current][next].cost;
            current = next;
        }

        // Return to the starting stop
        if (!valid || table[current][0].path.empty()) {
            continue;
        }

        total += table[current][0].cost;

        // Save the cheapest tour
        if (!found || total < bestCost) {
            bestCost = total;
            bestOrder = order;
            found = true;
        }

    } while (std::next_permutation(order.begin(), order.end()));

    // No valid tour
    if (!found) {
        return result;
    }

    // Store the paths in the best visiting order
    std::size_t current = 0;

    for (std::size_t next : bestOrder) {
        result.legs.push_back(table[current][next].path);
        current = next;
    }

    result.legs.push_back(table[current][0].path);
    result.totalCost = bestCost;

    return result;
}

}