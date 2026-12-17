#include "EditHistory.h"

namespace pf {

std::unique_ptr<PaintCommand> PaintCommand::fromDiff(const Map& before, const Map& after) {
    if (before.width() != after.width() || before.height() != after.height()) return nullptr;
    auto command = std::make_unique<PaintCommand>();
    for (int y = 0; y < after.height(); ++y)
        for (int x = 0; x < after.width(); ++x)
            if (before.at(x, y) != after.at(x, y)) command->changes_.push_back({x, y, before.at(x, y), after.at(x, y)});
    if (command->changes_.empty()) return nullptr;   // a stroke that changed nothing isn't an edit
    return command;
}

void PaintCommand::apply(Map& m) {
    for (const Change& c : changes_) m.set(c.x, c.y, c.after);
}

void PaintCommand::undo(Map& m) {
    for (const Change& c : changes_) m.set(c.x, c.y, c.before);
}

void EditHistory::push(std::unique_ptr<EditCommand> c) {
    if (!c) return;
    done_.push_back(std::move(c));
    undone_.clear();                               // a new edit: the undone ones no longer follow on
    if (done_.size() > kMaxSteps) done_.erase(done_.begin());
}

bool EditHistory::undo(Map& m) {
    if (done_.empty()) return false;
    done_.back()->undo(m);
    undone_.push_back(std::move(done_.back()));
    done_.pop_back();
    return true;
}

bool EditHistory::redo(Map& m) {
    if (undone_.empty()) return false;
    undone_.back()->apply(m);
    done_.push_back(std::move(undone_.back()));
    undone_.pop_back();
    return true;
}

void EditHistory::clear() {
    done_.clear();
    undone_.clear();
}

}
