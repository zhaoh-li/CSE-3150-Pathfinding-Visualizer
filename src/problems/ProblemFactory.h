#pragma once

#include "Problem.h"
#include "Tour.h"
#include "SpanningTree.h"
#include <memory>
#include <string>

namespace pf {

// Create a problem based on the selected mode
inline std::unique_ptr<Problem> problemFactory(
    const std::string& mode) {

    if (mode == "Waypoints") {
        return std::make_unique<WaypointProblem>();
    }

    if (mode == "Tour (exact)") {
        return std::make_unique<TourProblem>();
    }

    if (mode == "Minimum Spanning Tree") {
        return std::make_unique<SpanningTreeProblem>();
    }

    return nullptr;
}

}