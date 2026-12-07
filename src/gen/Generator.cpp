#include "Generator.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <random>
#include <utility>
#include <vector>

namespace pf {
std::string RandomWallGenerator::name() const { return "Random Walls"; }
Map RandomWallGenerator::generate(int w, int h, unsigned seed) {
    assert(w >= 3 && h >= 3);
    Map map(w, h, Terrain::Wall);
    std::mt19937 rng(seed);
    std::bernoulli_distribution wall(wallChance_);
    for (int y = 1; y < h - 1; ++y)
        for (int x = 1; x < w - 1; ++x)
            map.set(x, y, wall(rng) ? Terrain::Wall : Terrain::Grass);
    return map;
}
std::string CaveGenerator::name() const { return "Cave"; }
Map CaveGenerator::generate(int w, int h, unsigned seed) {
    assert(w >= 3 && h >= 3);
    Map map(w, h, Terrain::Wall);
    std::mt19937 rng(seed);
    std::bernoulli_distribution wall(0.45);
    for (int y = 1; y < h - 1; ++y)
        for (int x = 1; x < w - 1; ++x)
            map.set(x, y, wall(rng) ? Terrain::Wall : Terrain::Grass);
    for (int pass = 0; pass < smoothingPasses_; ++pass) {
        Map next(w, h, Terrain::Wall);
        for (int y = 1; y < h - 1; ++y) {
            for (int x = 1; x < w - 1; ++x) {
                int walls = 0;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        if ((dx || dy) && map.at(x + dx, y + dy) == Terrain::Wall) ++walls;
                next.set(x, y, walls >= 5 ? Terrain::Wall : Terrain::Grass);
            }
        }
        map = std::move(next);
    }
    return map;
}
std::string MazeGenerator::name() const { return "Maze"; }
Map MazeGenerator::generate(int w, int h, unsigned seed) {
    assert(w >= 3 && h >= 3);
    Map map(w, h, Terrain::Wall);
    std::mt19937 rng(seed);
    std::vector<std::pair<int, int>> stack{{1, 1}};
    map.set(1, 1, Terrain::Grass);
    while (!stack.empty()) {
        auto [x, y] = stack.back();
        std::array<std::pair<int, int>, 4> dirs{{{2, 0}, {-2, 0}, {0, 2}, {0, -2}}};
        std::shuffle(dirs.begin(), dirs.end(), rng);
        bool moved = false;
        for (auto [dx, dy] : dirs) {
            int nx = x + dx, ny = y + dy;
            if (nx <= 0 || nx >= w - 1 || ny <= 0 || ny >= h - 1) continue;
            if (map.at(nx, ny) != Terrain::Wall) continue;
            map.set(x + dx / 2, y + dy / 2, Terrain::Grass);
            map.set(nx, ny, Terrain::Grass);
            stack.emplace_back(nx, ny);
            moved = true;
            break;
        }
        if (!moved) stack.pop_back();
    }
    return map;
}
}
