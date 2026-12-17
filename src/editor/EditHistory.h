#pragma once
#include "gen/Map.h"
#include <cstddef>
#include <memory>
#include <vector>

namespace pf {

// Undo / redo with the Command pattern (W4 stretch). Each edit to a map is an object that knows
// how to do itself and how to take itself back, so the history never needs to know what kind
// of edit it holds.
class EditCommand {
public:
    virtual ~EditCommand() = default;
    virtual void apply(Map& m) = 0;                // do (or redo) the edit
    virtual void undo(Map& m) = 0;                 // take it back
};

// One brush stroke: every cell it changed, with the terrain before and after
class PaintCommand : public EditCommand {
public:
    struct Change { int x, y; Terrain before, after; };
    // The cells that differ between two maps of the same size; nullptr if none do (or the sizes differ)
    static std::unique_ptr<PaintCommand> fromDiff(const Map& before, const Map& after);
    void apply(Map& m) override;                   // sets every changed cell to 'after'
    void undo(Map& m) override;                    // sets every changed cell back to 'before'
    const std::vector<Change>& changes() const { return changes_; }
private:
    std::vector<Change> changes_;
};

// Two stacks: edits that can be undone, and edits that were undone and can be redone
class EditHistory {
public:
    static constexpr std::size_t kMaxSteps = 100;  // older edits are forgotten, oldest first
    void push(std::unique_ptr<EditCommand> c);     // a new edit (already applied); clears the redo list
    bool undo(Map& m);                             // false if there's nothing to undo
    bool redo(Map& m);                             // false if there's nothing to redo
    bool canUndo() const { return !done_.empty(); }
    bool canRedo() const { return !undone_.empty(); }
    void clear();                                  // a new or loaded map: the old edits don't fit it
private:
    std::vector<std::unique_ptr<EditCommand>> done_, undone_;   // the newest is at the back
};

}
