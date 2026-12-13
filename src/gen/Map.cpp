#include "Map.h"

#include <algorithm>
#include <limits>
#include <queue>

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

std::pair<int, int> mainAreaCellNear(const Map& m, int x, int y) {
    const int w = m.width(), h = m.height();
    // Label every open cell with the open area it belongs to: a search from each unlabelled cell
    std::vector<int> area(static_cast<std::size_t>(w) * h, -1);
    std::vector<int> areaSize;
    const int dx[] = {1, -1, 0, 0};
    const int dy[] = {0, 0, 1, -1};
    for (int sy = 0; sy < h; ++sy)
        for (int sx = 0; sx < w; ++sx) {
            if (area[sy * w + sx] != -1 || m.at(sx, sy) == Terrain::Wall) continue;
            const int id = static_cast<int>(areaSize.size());
            areaSize.push_back(0);
            std::queue<std::pair<int, int>> q;
            q.push({sx, sy});
            area[sy * w + sx] = id;
            while (!q.empty()) {
                const auto [cx, cy] = q.front();
                q.pop();
                ++areaSize[id];
                for (int i = 0; i < 4; ++i) {
                    const int nx = cx + dx[i], ny = cy + dy[i];
                    if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
                    if (area[ny * w + nx] != -1 || m.at(nx, ny) == Terrain::Wall) continue;
                    area[ny * w + nx] = id;
                    q.push({nx, ny});
                }
            }
        }
    if (areaSize.empty()) return {x, y};                           // no open cell at all
    const int largest = static_cast<int>(std::max_element(areaSize.begin(), areaSize.end()) - areaSize.begin());
    if (x >= 0 && x < w && y >= 0 && y < h && area[y * w + x] == largest) return {x, y};   // the usual case

    std::pair<int, int> best{x, y};
    long long bestDist = std::numeric_limits<long long>::max();
    for (int cy = 0; cy < h; ++cy)
        for (int cx = 0; cx < w; ++cx) {
            if (area[cy * w + cx] != largest) continue;
            const long long d = 1LL * (cx - x) * (cx - x) + 1LL * (cy - y) * (cy - y);
            if (d < bestDist) { bestDist = d; best = {cx, cy}; }
        }
    return best;
}
}
