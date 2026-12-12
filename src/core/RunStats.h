#pragma once
#include "Types.h"

namespace pf {
struct RunStats {
    int    nodesExpanded = 0;
    Cost   pathCost = 0;          // sum of real edge weights, for every algorithm
    int    pathLength = 0;        // edges, not nodes
    double micros = 0;            // W2  time inside start() and step() only, never the pauses between frames
};
}
