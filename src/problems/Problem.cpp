#include "Problem.h"
#include "SpanningTree.h"
#include "Tour.h"
#include "core/FindPath.h"
#include "core/Timer.h"
#include <utility>

namespace pf {

void Problem::setStops(std::vector<NodeId> stops) {
    stops_ = std::move(stops);
}

void Problem::setPathfinder(std::unique_ptr<Pathfinder> pf) {
    pf_ = std::move(pf);
}

std::string WaypointProblem::name() const {
    return "Waypoints";
}

ProblemResult WaypointProblem::solve(const Graph& g) {
    ProblemResult result;
    const double micros = timeIt([&] { result = route(g); });
    result.micros = micros;
    return result;
}

ProblemResult WaypointProblem::route(const Graph& g) {
    ProblemResult result;

    // No pathfinder or no stops
    if (!pf_ || stops_.empty()) {
        return result;
    }

    // Only one stop
    if (stops_.size() == 1) {
        result.legs.push_back(Path{stops_[0]});
        result.stopOrder = stops_;
        return result;
    }

    // Visit each stop in order
    for (std::size_t i = 1; i < stops_.size(); ++i) {
        NodeId start = stops_[i - 1];
        NodeId goal = stops_[i];

        // Repeated stop
        if (start == goal) {
            result.legs.push_back(Path{start});
            continue;
        }

        // Find the path using the selected algorithm
        Path path = findPath(*pf_, g, start, goal);

        // Discard all legs if a stop is unreachable
        if (path.empty()) {
            return ProblemResult{};
        }

        // Store the cost and path
        result.totalCost += pf_->stats().pathCost;
        result.legs.push_back(std::move(path));
    }

    result.stopOrder = stops_;          // waypoints keep the order they were given
    return result;
}

// Adding a mode means adding one line here; C's menu picks it up from names()
const Factory<Problem>& problemFactory() {
    static const Factory<Problem> factory = [] {
        Factory<Problem> f;
        f.add("MST", [] { return std::make_unique<SpanningTreeProblem>(); });
        f.add("Waypoints", [] { return std::make_unique<WaypointProblem>(); });
        f.add("Tour (exact)", [] { return std::make_unique<TourProblem>(TourProblem::Method::BruteForce); });
        f.add("Tour (Held-Karp)", [] { return std::make_unique<TourProblem>(TourProblem::Method::HeldKarp); });   // W4
        f.add("Tour (nearest neighbor)", [] { return std::make_unique<TourProblem>(TourProblem::Method::NearestNeighbor); });
        return f;
    }();
    return factory;
}

}
