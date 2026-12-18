#pragma once

#include "Problem.h"
#include <vector>

namespace pf {

// Connects all stops with the lowest total cost
class SpanningTreeProblem : public Problem {
public:
    std::string name() const override;
    ProblemResult solve(const Graph& g) override;

private:
    std::vector<std::size_t> parent;
    std::vector<std::size_t> rank;

    std::size_t find(std::size_t node);
    bool unite(std::size_t a, std::size_t b);
};

}