#pragma once
#include "GeoTypes.h"
#include "core/Graph.h"
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace pf {

// What the loader returns. C's App owns it after loading.
struct RoadMap {                                       // W2
    Graph graph;                                       // W2  node x, y = meters from the middle of the area,
                                                       //     x east, y south (so north is up on screen)
                                                       // W3  edge weight = seconds of travel in this mode
    std::vector<LatLon> coords;                        // W3  real position of each node, by node ID
    std::unordered_map<std::string, NodeId> places;    // W3  "Library" -> its nearest road node
    std::map<std::pair<NodeId, NodeId>, std::string> streetOf;   // W3  street name per edge (from, to);
                                                       //     unnamed roads get a label such as "Footpath"
    std::set<std::pair<NodeId, NodeId>> footpaths;     // W3  edges (from, to) on a footway, path, pedestrian
                                                       //     street or steps, so the app can draw them
                                                       //     differently. Always empty when driving.
    float heuristicScale = 1.0f;                       // W3  1 / top speed in m/s; C passes it to A*
};

// Collects roads, then turns them into one searchable graph.
class RoadGraphBuilder {                               // W2
public:
    RoadGraphBuilder() = default;                      // W2  walking
    explicit RoadGraphBuilder(TravelMode mode);        // W3
    // W3  replaces the W2 line. Roads whose type isn't in the speed table for this mode are skipped
    //     (footpaths when driving). One-way only matters when driving; the points are in travel order.
    void addRoad(const std::vector<OsmPoint>& points, bool oneWay = false,
                 const std::string& type = "residential", const std::string& name = "");
    // Joins roads where they share a point, keeps only the largest connected piece (driving: only the
    // nodes that can reach, and be reached from, its central node), numbers its nodes 0 .. n-1 and
    // converts lat / lon to meters. An empty graph if nothing was added.
    RoadMap build();                                   // W2
    // After build(): the node an OpenStreetMap point became, if it was kept
    std::optional<NodeId> nodeOf(long long osmId) const;   // W2  for tests and checking routes
    static Cost haversine(LatLon a, LatLon b);         // W2  meters along the Earth's surface
    static float speedFor(const std::string& roadType, TravelMode mode);   // W3  m/s, 0 = not included
    static std::string labelFor(const std::string& roadType);             // W3  for roads with no name
    static bool isFootpath(const std::string& roadType);                  // W3  footway, path, pedestrian, steps
private:
    struct Road {
        std::vector<long long> ids;                    // point IDs in travel order
        bool oneWay;
        float speed;                                   // m/s in this mode
        std::string type, name;
    };
    TravelMode mode_ = TravelMode::Walk;               // W3
    std::unordered_map<long long, LatLon> points_;     // every point seen, by its OpenStreetMap ID
    std::vector<Road> roads_;
    std::unordered_map<long long, NodeId> nodeOf_;     // filled by build()
};

}
