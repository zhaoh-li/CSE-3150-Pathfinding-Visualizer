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
constexpr float kKmh = 1.0f / 3.6f;                    // km/h -> m/s
constexpr float kWalkSpeed = 5 * kKmh;                 // every walkable road, about 1.39 m/s
constexpr float kTopDriveSpeed = 50 * kKmh;            // primary roads, about 13.9 m/s
}  // namespace

RoadGraphBuilder::RoadGraphBuilder(TravelMode mode) : mode_(mode) {}

// The speed table in TODO_E.md. These are project assumptions, not legal limits.
bool RoadGraphBuilder::isFootpath(const std::string& type) {
    return type == "footway" || type == "path" || type == "pedestrian" || type == "steps";
}

float RoadGraphBuilder::speedFor(const std::string& type, TravelMode mode) {
    const bool foot = isFootpath(type);
    const bool street = type == "residential" || type == "living_street" || type == "unclassified";
    const bool fast = type == "tertiary" || type == "secondary";
    if (!foot && !street && !fast && type != "service" && type != "primary") return 0;   // not in the table
    if (mode == TravelMode::Walk) return kWalkSpeed;
    if (foot) return 0;                                 // footpaths are walk-only
    if (street) return 25 * kKmh;
    if (type == "service") return 15 * kKmh;
    if (fast) return 40 * kKmh;
    return kTopDriveSpeed;                              // primary
}

// Most campus paths have no name (only 107 of 1,640 roads do), so route stats show their type instead
std::string RoadGraphBuilder::labelFor(const std::string& type) {
    if (type == "footway" || type == "path" || type == "pedestrian") return "Footpath";
    if (type == "steps") return "Steps";
    if (type == "service") return "Service road";
    return "Unnamed road";
}

void RoadGraphBuilder::addRoad(const std::vector<OsmPoint>& points, bool oneWay, const std::string& type,
                               const std::string& name) {
    const float speed = speedFor(type, mode_);
    if (speed <= 0) return;                             // not a road in this mode
    Road road{{}, oneWay && mode_ == TravelMode::Drive, speed, type, name.empty() ? labelFor(type) : name};
    road.ids.reserve(points.size());
    for (const OsmPoint& p : points) {
        points_[p.osmId] = p.pos;
        road.ids.push_back(p.osmId);
    }
    roads_.push_back(std::move(road));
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
    for (const Road& road : roads_)
        for (long long id : road.ids)
            if (temp.emplace(id, static_cast<int>(osmOf.size())).second) osmOf.push_back(id);
    const int n = static_cast<int>(osmOf.size());
    if (n == 0) return RoadMap{};

    // 2. Link neighboring points on each road; a point shared by two roads joins them.
    //    `adjacent` ignores direction (for finding pieces); `forward` and `backward` respect it.
    struct Link { int a, b; Cost seconds; bool oneWay; const std::string* street; bool foot; };
    std::vector<Link> links;
    std::vector<std::vector<int>> adjacent(n), forward(n), backward(n);
    for (const Road& road : roads_)
        for (std::size_t i = 1; i < road.ids.size(); ++i) {
            const int a = temp[road.ids[i - 1]], b = temp[road.ids[i]];
            if (a == b) continue;                       // the same point listed twice in a row
            const Cost meters = std::max(haversine(points_[road.ids[i - 1]], points_[road.ids[i]]), kMinEdgeMeters);
            links.push_back({a, b, meters / road.speed, road.oneWay, &road.name, isFootpath(road.type)});
            adjacent[a].push_back(b);
            adjacent[b].push_back(a);
            forward[a].push_back(b);
            backward[b].push_back(a);
            if (!road.oneWay) { forward[b].push_back(a); backward[a].push_back(b); }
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

    // 5. Driving: one-way roads can trap you inside the piece. Pick the node nearest the piece's
    //    middle, and keep only the nodes it can reach AND that can reach it back (one search along
    //    the roads, one against them). Then every kept node can reach every other.
    std::vector<bool> kept(n);
    for (int t = 0; t < n; ++t) kept[t] = piece[t] == keep;
    if (mode_ == TravelMode::Drive) {
        double pMinLat = 90, pMaxLat = -90, pMinLon = 180, pMaxLon = -180;
        for (int t = 0; t < n; ++t) {
            if (!kept[t]) continue;
            const LatLon p = points_[osmOf[t]];
            pMinLat = std::min(pMinLat, p.lat); pMaxLat = std::max(pMaxLat, p.lat);
            pMinLon = std::min(pMinLon, p.lon); pMaxLon = std::max(pMaxLon, p.lon);
        }
        const LatLon pieceMiddle{(pMinLat + pMaxLat) / 2, (pMinLon + pMaxLon) / 2};
        int center = -1;
        Cost best = std::numeric_limits<Cost>::infinity();
        for (int t = 0; t < n; ++t)
            if (kept[t] && haversine(points_[osmOf[t]], pieceMiddle) < best) {
                best = haversine(points_[osmOf[t]], pieceMiddle);
                center = t;
            }
        auto reachable = [&](const std::vector<std::vector<int>>& edges) {
            std::vector<bool> seen(n, false);
            std::queue<int> q;
            q.push(center);
            seen[center] = true;
            while (!q.empty()) {
                const int cur = q.front();
                q.pop();
                for (int next : edges[cur])
                    if (!seen[next]) { seen[next] = true; q.push(next); }
            }
            return seen;
        };
        const std::vector<bool> there = reachable(forward), back = reachable(backward);
        for (int t = 0; t < n; ++t) kept[t] = there[t] && back[t];
    }

    // 6. Number the kept points 0 .. n-1 and place them in meters around their middle
    minLat = 90; maxLat = -90; minLon = 180; maxLon = -180;
    for (int t = 0; t < n; ++t) {
        if (!kept[t]) continue;
        const LatLon p = points_[osmOf[t]];
        minLat = std::min(minLat, p.lat); maxLat = std::max(maxLat, p.lat);
        minLon = std::min(minLon, p.lon); maxLon = std::max(maxLon, p.lon);
    }
    const double lat0 = (minLat + maxLat) / 2, lon0 = (minLon + maxLon) / 2;
    const double metersPerDegLat = kEarthRadius * kDegToRad;
    const double metersPerDegLon = metersPerDegLat * std::cos(lat0 * kDegToRad);  // shrinks away from the equator

    RoadMap map;
    map.heuristicScale = 1.0f / (mode_ == TravelMode::Walk ? kWalkSpeed : kTopDriveSpeed);
    std::vector<NodeId> newId(n, -1);
    for (int t = 0; t < n; ++t) {
        if (!kept[t]) continue;
        const LatLon p = points_[osmOf[t]];
        const float x = static_cast<float>((p.lon - lon0) * metersPerDegLon);
        const float y = static_cast<float>(-(p.lat - lat0) * metersPerDegLat);  // minus: north is up
        newId[t] = map.graph.addNode(x, y);
        map.coords.push_back(p);                        // same order as the IDs
        nodeOf_[osmOf[t]] = newId[t];
    }
    // Two roads can join the same pair of points. The graph keeps the cheaper edge, so the street
    // name and whether it's a footpath come from the cheaper road too.
    std::map<std::pair<NodeId, NodeId>, Cost> named;
    auto nameEdge = [&](NodeId from, NodeId to, Cost seconds, const std::string& street, bool foot) {
        auto it = named.find({from, to});
        if (it != named.end() && it->second <= seconds) return;
        named[{from, to}] = seconds;
        map.streetOf[{from, to}] = street;
        if (foot) map.footpaths.insert({from, to});
        else map.footpaths.erase({from, to});
    };
    for (const Link& l : links) {
        if (!kept[l.a] || !kept[l.b]) continue;
        const NodeId a = newId[l.a], b = newId[l.b];
        map.graph.addEdge(a, b, l.seconds);
        nameEdge(a, b, l.seconds, *l.street, l.foot);
        if (!l.oneWay) {
            map.graph.addEdge(b, a, l.seconds);
            nameEdge(b, a, l.seconds, *l.street, l.foot);
        }
    }
    return map;
}

std::optional<NodeId> RoadGraphBuilder::nodeOf(long long osmId) const {
    auto it = nodeOf_.find(osmId);
    if (it == nodeOf_.end()) return std::nullopt;
    return it->second;
}

}
