#pragma once
#include "core/Algorithm.h"
#include <memory>
#include <string>
#include <vector>

namespace pf {

// A place as text: 1 -> "1st", 2 -> "2nd", 11 -> "11th", 22 -> "22nd". 0 or less -> "".
std::string ordinal(int n);

// Race mode (W4 stretch): the algorithms the user ticked, on the same graph, start and goal,
// stepped together one node each per tick. Only the race itself lives here; the App draws every
// racer through the Renderer, like everything else, so this class has no raylib code.
class RaceView {
public:
    // Takes the pathfinders (made by the App, so weight and heuristic scale are already set)
    void start(const Graph& g, std::vector<std::unique_ptr<Pathfinder>> racers, NodeId start, NodeId goal);
    void step();                                   // one node for each racer that isn't finished yet
    void clear();                                  // drop them all: call BEFORE the graph changes
    bool running() const { return !runners_.empty(); }
    bool finished() const;                         // every racer is done
    int size() const { return static_cast<int>(runners_.size()); }
    bool done(int i) const { return done_[i]; }
    const Pathfinder& runner(int i) const { return *runners_[i]; }
    int stepsTaken(int i) const { return steps_[i]; }
    std::vector<std::string> names() const;        // in racing order
    // 1 = needed the fewest steps; ties share a place. 0 = still running or no route.
    // A place never changes once given: anyone still running has already taken more steps.
    int place(int i) const;
    bool cheapest(int i) const;                    // once all are done: within 0.001 of the lowest cost
private:
    bool hasRoute(int i) const { return done_[i] && !runners_[i]->path().empty(); }
    std::vector<std::unique_ptr<Pathfinder>> runners_;
    std::vector<int> steps_;
    std::vector<bool> done_;
};

}
