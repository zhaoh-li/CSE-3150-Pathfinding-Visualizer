#pragma once
#include "Terrain.h"
#include "core/Graph.h"
#include <cassert>
#include <vector>

namespace pf {
template <typename T>
class Grid {
public:
    Grid(int width = 0, int height = 0, T fill = T{}) : width_(width), height_(height) {
        assert(width >= 0 && height >= 0);
        cells_.assign(static_cast<std::size_t>(width) * height, fill);
    }
    T& at(int x, int y) {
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
    std::vector<T> cells_;
};

class Map {
public:
    Map(int width = 0, int height = 0, Terrain fill = Terrain::Grass);
    int width() const;
    int height() const;
    Terrain at(int x, int y) const;
    void set(int x, int y, Terrain t);
    GridGraph toGraph() const;
private:
    Grid<Terrain> cells_;
};
}
