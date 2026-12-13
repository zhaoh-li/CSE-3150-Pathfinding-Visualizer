#include "RoadGraphBuilder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace pf {

namespace {
constexpr double kEarthRadius = 6371000.0;             // meters
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
// Two different OpenStreetMap points can sit at the same spot. A 0 m edge would be ignored by
// Graph::addEdge and split the map there, so very short edges get this minimum instead.
constexpr Cost kMinEdgeMeters = 0.01f;
}  // namespace

void RoadGraphBuilder::addRoad(const std::vector<OsmPoint>& points) {
    std::vector<long long> ids;
    ids.reserve(points.size());
    for (const OsmPoint& p : points) {
        points_[p.osmId] = p.pos;
        ids.push_back(p.osmId);
    }
    roads_.push_back(std::move(ids));
}

Cost RoadGraphBuilder::haversine(LatLon a, LatLon b) {
    const double dLat = (b.lat - a.lat) * kDegToRad;
    const double dLon = (b.lon - a.lon) * kDegToRad;
    const double h = std::sin(dLat / 2) * std::sin(dLat / 2) +
                     std::cos(a.lat * kDegToRad) * std::cos(b.lat * kDegToRad) *
                         std::sin(dLon / 2) * std::sin(dLon / 2);
    return static_cast<Cost>(2 * kEarthRadius * std::asin(std::sqrt(std::min(1.0, h))));
}

RoadMap RoadGraphBuilder::build() {
    nodeOf_.clear();

    // 1. Give every point used by a road a temporary number, in the order first seen
    std::unordered_map<long long, int> temp;
    std::vector<long long> osmOf;
    for (const auto& road : roads_)
        for (long long id : road)
            if (temp.emplace(id, static_cast<int>(osmOf.size())).second) osmOf.push_back(id);
    const int n = static_cast<int>(osmOf.size());
    if (n == 0) return RoadMap{};

    // 2. Link neighboring points on each road; a point shared by two roads joins them
    struct Link { int a, b; Cost meters; };
    std::vector<Link> links;
    std::vector<std::vector<int>> adjacent(n);
    for (const auto& road : roads_)
        for (std::size_t i = 1; i < road.size(); ++i) {
            const int a = temp[road[i - 1]], b = temp[road[i]];
            if (a == b) continue;                       // the same point listed twice in a row
            const Cost meters = std::max(haversine(points_[road[i - 1]], points_[road[i]]), kMinEdgeMeters);
            links.push_back({a, b, meters});
            adjacent[a].push_back(b);
            adjacent[b].push_back(a);
        }

    // 3. Find the connected pieces with a search from every point not reached yet
    std::vector<int> piece(n, -1);
    std::vector<int> pieceSize;
    for (int s = 0; s < n; ++s) {
        if (piece[s] != -1) continue;
        const int id = static_cast<int>(pieceSize.size());
        pieceSize.push_back(0);
        std::queue<int> q;
        q.push(s);
        piece[s] = id;
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            ++pieceSize[id];
            for (int next : adjacent[cur])
                if (piece[next] == -1) { piece[next] = id; q.push(next); }
        }
    }

    // 4. Keep the largest piece; on a tie, the one that comes nearest the middle of the area
    double minLat = 90, maxLat = -90, minLon = 180, maxLon = -180;
    for (long long id : osmOf) {
        const LatLon p = points_[id];
        minLat = std::min(minLat, p.lat); maxLat = std::max(maxLat, p.lat);
        minLon = std::min(minLon, p.lon); maxLon = std::max(maxLon, p.lon);
    }
    const LatLon middle{(minLat + maxLat) / 2, (minLon + maxLon) / 2};
    std::vector<Cost> nearestToMiddle(pieceSize.size(), std::numeric_limits<Cost>::infinity());
    for (int t = 0; t < n; ++t)
        nearestToMiddle[piece[t]] = std::min(nearestToMiddle[piece[t]], haversine(points_[osmOf[t]], middle));
    int keep = 0;
    for (int p = 1; p < static_cast<int>(pieceSize.size()); ++p)
        if (pieceSize[p] > pieceSize[keep] ||
            (pieceSize[p] == pieceSize[keep] && nearestToMiddle[p] < nearestToMiddle[keep]))
            keep = p;

    // 5. Number the kept points 0 .. n-1 and place them in meters around the kept piece's middle
    minLat = 90; maxLat = -90; minLon = 180; maxLon = -180;
    for (int t = 0; t < n; ++t) {
        if (piece[t] != keep) continue;
        const LatLon p = points_[osmOf[t]];
        minLat = std::min(minLat, p.lat); maxLat = std::max(maxLat, p.lat);
        minLon = std::min(minLon, p.lon); maxLon = std::max(maxLon, p.lon);
    }
    const double lat0 = (minLat + maxLat) / 2, lon0 = (minLon + maxLon) / 2;
    const double metersPerDegLat = kEarthRadius * kDegToRad;
    const double metersPerDegLon = metersPerDegLat * std::cos(lat0 * kDegToRad);  // shrinks away from the equator

    RoadMap map;
    std::vector<NodeId> newId(n, -1);
    for (int t = 0; t < n; ++t) {
        if (piece[t] != keep) continue;
        const LatLon p = points_[osmOf[t]];
        const float x = static_cast<float>((p.lon - lon0) * metersPerDegLon);
        const float y = static_cast<float>(-(p.lat - lat0) * metersPerDegLat);  // minus: north is up
        newId[t] = map.graph.addNode(x, y);
        nodeOf_[osmOf[t]] = newId[t];
    }
    for (const Link& l : links)
        if (piece[l.a] == keep) map.graph.addTwoWayEdge(newId[l.a], newId[l.b], l.meters);
    return map;
}

std::optional<NodeId> RoadGraphBuilder::nodeOf(long long osmId) const {
    auto it = nodeOf_.find(osmId);
    if (it == nodeOf_.end()) return std::nullopt;
    return it->second;
}

}
