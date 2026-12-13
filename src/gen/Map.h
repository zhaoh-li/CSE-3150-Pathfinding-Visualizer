#pragma once
#include "Terrain.h"
#include "core/Graph.h"
#include <cassert>
#include <utility>
#include <vector>

namespace pf {

// A 2D container. It's a template, so its code goes here in Map.h, not in the .cpp.
template <typename T>
class Grid {                                      // W3
public:
    Grid(int width = 0, int height = 0, T fill = T{}) : width_(width), height_(height) {
        assert(width >= 0 && height >= 0);
        cells_.assign(static_cast<std::size_t>(width) * height, fill);
    }
    T& at(int x, int y) {                         // asserts outside the grid
        assert(x >= 0 && x < width_ && y >= 0 && y < height_);
        return cells_[static_cast<std::size_t>(y) * width_ + x];
    }
    const T& at(int x, int y) const {
        assert(x >= 0 && x < width_ && y >= 0 && y < height_);
        return cells_[static_cast<std::size_t>(y) * width_ + x];
    }
    int width() const { return width_; }
    int height() const { return height_; }
private:
    int width_, height_;
    std::vector<T> cells_;                        // row by row
};

// What generators return. Cells are private, so the W3 switch to Grid breaks nobody.
class Map {                                       // W1
public:
    Map(int width = 0, int height = 0, Terrain fill = Terrain::Grass);
    int     width() const;
    int     height() const;
    Terrain at(int x, int y) const;               // asserts outside the map
    void    set(int x, int y, Terrain t);         // ignores cells outside the map
    GridGraph toGraph() const;                    // 4 directions; no edges into or out of walls;
                                                  // edge weight = cost of the cell entered
private:
    Grid<Terrain> cells_;                         // W3 (was a std::vector in W1)
};

// W3  The open cell nearest (x, y) that is in the map's largest open area (4 directions, any
// terrain but wall). Returns (x, y) itself when it's already there, and (x, y) unchanged when the
// map has no open cell at all. On a tie, the first cell row by row wins.
// Used by the App and the Benchmark to place start and goal, since corners in caves are often
// sealed off from the rest of the map.
std::pair<int, int> mainAreaCellNear(const Map& m, int x, int y);

}
