#pragma once

#include "Problem.h"
#include <vector>

namespace pf {

class TourProblem : public Problem {
public:
    std::string name() const override;
    ProblemResult solve(const Graph& g) override;

private:
    struct Route {
        Cost cost = 0;
        Path path;
    };

    std::vector<std::vector<Route>> distanceTable(const Graph& g);
};

}

