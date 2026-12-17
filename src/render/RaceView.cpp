#include "RaceView.h"

#include <algorithm>

namespace pf {

std::string ordinal(int n) {
    if (n <= 0) return "";
    const int lastTwo = n % 100, last = n % 10;
    const char* suffix = (lastTwo >= 11 && lastTwo <= 13) ? "th"     // 11th, 12th, 13th, 111th
                       : last == 1 ? "st" : last == 2 ? "nd" : last == 3 ? "rd" : "th";
    return std::to_string(n) + suffix;
}

void RaceView::start(const Graph& g, std::vector<std::unique_ptr<Pathfinder>> racers, NodeId start, NodeId goal) {
    runners_ = std::move(racers);
    steps_.assign(runners_.size(), 0);
    done_.assign(runners_.size(), false);
    for (auto& r : runners_) r->start(g, start, goal);
}

// A racer whose step() says it's finished stops counting, so stepsTaken is how long it needed
void RaceView::step() {
    for (int i = 0; i < size(); ++i) {
        if (done_[i]) continue;
        ++steps_[i];
        if (!runners_[i]->step()) done_[i] = true;
    }
}

void RaceView::clear() {
    runners_.clear();
    steps_.clear();
    done_.clear();
}

bool RaceView::finished() const {
    return running() && std::all_of(done_.begin(), done_.end(), [](bool d) { return d; });
}

std::vector<std::string> RaceView::names() const {
    std::vector<std::string> out;
    for (const auto& r : runners_) out.push_back(r->name());
    return out;
}

int RaceView::place(int i) const {
    if (!hasRoute(i)) return 0;
    int ahead = 0;
    for (int j = 0; j < size(); ++j)
        if (hasRoute(j) && steps_[j] < steps_[i]) ++ahead;
    return ahead + 1;
}

bool RaceView::cheapest(int i) const {
    if (!finished() || !hasRoute(i)) return false;
    Cost best = runners_[i]->stats().pathCost;
    for (int j = 0; j < size(); ++j)
        if (hasRoute(j)) best = std::min(best, runners_[j]->stats().pathCost);
    return runners_[i]->stats().pathCost - best < 1e-3f;
}

}
