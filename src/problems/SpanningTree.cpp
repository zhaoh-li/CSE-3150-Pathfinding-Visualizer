#include "SpanningTree.h"
#include "core/FindPath.h"
#include <algorithm>
#include <numeric>
#include <utility>

namespace pf {

std::string SpanningTreeProblem::name() const {
    return "Minimum Spanning Tree";
}

// Find the root of a group
std::size_t SpanningTreeProblem::find(std::size_t node) {
    if (parent[node] != node) {
        parent[node] = find(parent[node]);
    }

    return parent[node];
}

// Join two different groups
bool SpanningTreeProblem::unite(std::size_t a, std::size_t b) {
    a = find(a);
    b = find(b);

    // Already connected
    if (a == b) {
        return false;
    }

    if (rank[a] < rank[b]) {
        std::swap(a, b);
    }

    parent[b] = a;

    if (rank[a] == rank[b]) {
        ++rank[a];
    }

    return true;
}

ProblemResult SpanningTreeProblem::solve(const Graph& g) {
    ProblemResult result;

    if (!pf_ || stops_.empty()) {
        return result;
    }

    if (stops_.size() == 1) {
        result.legs.push_back(Path{stops_[0]});
        return result;
    }

    struct Edge {
        std::size_t start;
        std::size_t end;
        Cost cost;
        Path path;
    };

    std::vector<Edge> edges;
    std::size_t n = stops_.size();

    // Initialize each stop as its own group
    parent.resize(n);
    rank.assign(n, 0);

    std::iota(parent.begin(), parent.end(), 0);

    // Calculate paths between all pairs of stops
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1; j < n; ++j) {

            if (stops_[i] == stops_[j]) {
                edges.push_back({i, j, 0, Path{stops_[i]}});
                continue;
            }

            Path path = findPath(*pf_, g, stops_[i], stops_[j]);

            if (!path.empty()) {
                edges.push_back({
                    i,
                    j,
                    pf_->stats().pathCost,
                    std::move(path)
                });
            }
        }
    }

    // Sort edges from lowest to highest cost
    std::sort(edges.begin(), edges.end(),
        [](const Edge& a, const Edge& b) {
            return a.cost < b.cost;
        });

    // Add the cheapest edges without creating cycles
    for (const auto& edge : edges) {
        if (unite(edge.start, edge.end)) {
            result.legs.push_back(edge.path);
            result.totalCost += edge.cost;
        }

        if (result.legs.size() == n - 1) {
            break;
        }
    }

    // Return an empty result if stops are disconnected
    if (result.legs.size() != n - 1) {
        return ProblemResult{};
    }

    return result;
}

}