#include "Map.h"

namespace pf {
Map::Map(int width, int height, Terrain fill) : cells_(width, height, fill) {}
int Map::width() const { return cells_.width(); }
int Map::height() const { return cells_.height(); }
Terrain Map::at(int x, int y) const { return cells_.at(x, y); }
void Map::set(int x, int y, Terrain t) {
    if (x >= 0 && x < width() && y >= 0 && y < height()) cells_.at(x, y) = t;
}
GridGraph Map::toGraph() const {
    GridGraph graph(width(), height());
    const int dx[] = {1, -1, 0, 0};
    const int dy[] = {0, 0, 1, -1};
    for (int y = 0; y < height(); ++y) {
        for (int x = 0; x < width(); ++x) {
            if (at(x, y) == Terrain::Wall) continue;
            for (int i = 0; i < 4; ++i) {
                int nx = x + dx[i], ny = y + dy[i];
                if (nx < 0 || nx >= width() || ny < 0 || ny >= height()) continue;
                if (at(nx, ny) == Terrain::Wall) continue;
                graph.addEdge(graph.id(x, y), graph.id(nx, ny), cost(at(nx, ny)));
            }
        }
    }
    return graph;
}
}
