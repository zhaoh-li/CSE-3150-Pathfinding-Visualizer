#pragma once
#include "GeoTypes.h"
#include "core/Graph.h"
#include <optional>
#include <unordered_map>
#include <vector>

namespace pf {

// What the loader returns. C's App owns it after loading.
struct RoadMap {                                       // W2
    Graph graph;                                       // W2  node x, y = meters from the middle of the area,
                                                       //     x east, y south (so north is up on screen)
};

// Collects roads, then turns them into one searchable graph.
class RoadGraphBuilder {                               // W2
public:
    void addRoad(const std::vector<OsmPoint>& points); // W2  every road both ways, weight = meters
    // Joins roads where they share a point, keeps only the largest connected piece, numbers its
    // nodes 0 .. n-1 and converts lat / lon to meters. An empty graph if nothing was added.
    RoadMap build();                                   // W2
    // After build(): the node an OpenStreetMap point became, if it was kept
    std::optional<NodeId> nodeOf(long long osmId) const;   // W2  for tests and checking routes
    static Cost haversine(LatLon a, LatLon b);         // W2  meters along the Earth's surface
private:
    std::unordered_map<long long, LatLon> points_;     // every point seen, by its OpenStreetMap ID
    std::vector<std::vector<long long>> roads_;        // each road as its list of point IDs
    std::unordered_map<long long, NodeId> nodeOf_;     // filled by build()
};

}
