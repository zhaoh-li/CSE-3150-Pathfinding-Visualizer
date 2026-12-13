#pragma once
#include "gen/Generator.h"
#include "core/Timer.h"            // A's timeIt
#include <string>
#include <vector>

namespace pf {

struct BenchmarkRow {                                                // W3
    std::string algorithm;
    double avgMicros = 0, avgExpanded = 0;   // over every map
    double avgCost = 0;                      // over successful searches only; 0 if none
    int    successes = 0;                    // maps where the goal was reachable
};

// Runs every algorithm on the same maps. Console only; the table goes in the report.
class Benchmark {                                                    // W3
public:
    // Seeds 1 .. mapCount. Start (1, 1) and goal (size - 2, size - 2), both set to grass, then each
    // moved to the nearest cell in the largest open area if it's sealed off (mainAreaCellNear).
    std::vector<BenchmarkRow> run(MapGenerator& gen, int mapCount, int size);   // Release build only
    static void print(const std::vector<BenchmarkRow>& rows);                    // markdown table
};

}
