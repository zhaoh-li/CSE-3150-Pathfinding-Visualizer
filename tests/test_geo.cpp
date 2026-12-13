#include <cassert>
#include <iostream>
#include <nlohmann/json.hpp>
#include <unordered_set>
#include <filesystem>
#include <fstream>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include "geo/GeoTypes.h"
#include "geo/OsmLoader.h"
#include "geo/Places.h"
#include "geo/RoadGraphBuilder.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include <cmath>
#include <iomanip>
#include <vector>

// ---- Road graph tests (week 2) ----

static pf::OsmPoint at(long long id, double lat, double lon) { return {id, {lat, lon}}; }

// Small maps worked out by hand
static void testRoadGraphBuilder() {
    // 0.001 degrees of latitude is 6,371,000 m * 0.001 * pi / 180 = 111.19 m
    const pf::Cost d = pf::RoadGraphBuilder::haversine({41.800, -72.250}, {41.801, -72.250});
    assert(std::fabs(d - 111.19f) < 0.05f);

    // Two roads sharing point 2 are joined there; a separate two-point road (20-21) is dropped.
    // The small road is added first, so "keep the first piece" would be caught.
    pf::RoadGraphBuilder b;
    b.addRoad({at(20, 41.900, -72.100), at(21, 41.901, -72.100)});
    b.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)});
    b.addRoad({at(2, 41.801, -72.250), at(3, 41.801, -72.249)});
    pf::RoadMap m = b.build();
    assert(m.graph.nodeCount() == 3);                        // IDs 0, 1, 2: no gaps
    assert(!b.nodeOf(20) && !b.nodeOf(21));                  // the smaller piece is gone
    const pf::NodeId n1 = *b.nodeOf(1), n2 = *b.nodeOf(2), n3 = *b.nodeOf(3);
    assert(m.graph.neighbors(n2).size() == 2);               // the shared point links both roads
    assert(m.graph.neighbors(n1).size() == 1 && m.graph.neighbors(n1)[0].to == n2);   // both ways
    assert(std::fabs(m.graph.neighbors(n1)[0].weight - 111.19f) < 0.05f);

    // North is up (smaller y) and east is right (bigger x)
    assert(m.graph.node(n2).y < m.graph.node(n1).y);
    assert(m.graph.node(n3).x > m.graph.node(n2).x);

    // nearestNode on each node's own position finds that node
    pf::Places places;
    for (pf::NodeId id = 0; id < m.graph.nodeCount(); ++id)
        assert(places.nearestNode(m, m.graph.node(id).x, m.graph.node(id).y) == id);

    // Two different points at the very same spot still connect (no 0 m edge)
    pf::RoadGraphBuilder same;
    same.addRoad({at(1, 41.8, -72.25), at(2, 41.8, -72.25), at(3, 41.801, -72.25)});
    assert(same.build().graph.nodeCount() == 3);

    // Nothing added gives an empty map; a missing file gives nothing
    assert(pf::RoadGraphBuilder().build().graph.nodeCount() == 0);
    assert(!pf::OsmLoader::load("no_such_file.json").has_value());
    std::cout << "Road graph builder tests passed!" << std::endl;
}

// The campus map: the largest piece, and A's BFS reaches all of it
static void testCampusGraph() {
    std::optional<pf::RoadMap> campus = pf::OsmLoader::load("data/uconn_storrs_roads.json");
    assert(campus.has_value());
    const int n = campus->graph.nodeCount();
    std::cout << "Campus road graph: " << n << " nodes" << std::endl;
    assert(n == 8273);                                        // the largest of the 8 groups

    // BFS toward an extra node that nothing reaches: it explores everything it can, then stops
    pf::Graph g = campus->graph;
    const pf::NodeId unreachable = g.addNode();
    pf::BFS bfs;
    assert(pf::findPath(bfs, g, 0, unreachable).empty());
    assert(bfs.stats().nodesExpanded == n);
}

// One known route, to compare with a map app by hand:
// North Eagleville Road, from Storrs Road to Hillside Road (both are road crossings)
static void testKnownRoute() {
    const long long fromOsm = 178285802, toOsm = 178280377;
    std::optional<pf::OsmData> data = pf::OsmLoader::parse("data/uconn_storrs_roads.json");
    assert(data.has_value());
    std::unordered_map<long long, pf::LatLon> position;
    for (const pf::OsmPoint& p : data->points) position[p.osmId] = p.pos;

    pf::RoadGraphBuilder b;
    for (const pf::OsmRoad& road : data->roads) {
        std::vector<pf::OsmPoint> points;
        for (long long id : road.pointIds) points.push_back({id, position.at(id)});
        b.addRoad(points);
    }
    pf::RoadMap m = b.build();
    assert(b.nodeOf(fromOsm) && b.nodeOf(toOsm));

    pf::Dijkstra dijkstra;
    const pf::Path route = pf::findPath(dijkstra, m.graph, *b.nodeOf(fromOsm), *b.nodeOf(toOsm));
    assert(!route.empty());
    const pf::Cost meters = dijkstra.stats().pathCost;
    const pf::Cost straight = pf::RoadGraphBuilder::haversine(position.at(fromOsm), position.at(toOsm));
    assert(meters >= straight && meters <= 2 * straight);     // a real route: longer, but not wildly

    const pf::LatLon a = position.at(fromOsm), z = position.at(toOsm);
    std::cout << std::fixed << std::setprecision(6)
              << "Known route (compare with a map app, walking):\n"
              << "  from " << a.lat << ", " << a.lon << "  (Storrs Rd / N Eagleville Rd)\n"
              << "  to   " << z.lat << ", " << z.lon << "  (Hillside Rd / N Eagleville Rd)\n"
              << std::setprecision(0) << "  route " << meters << " m, straight line " << straight << " m, "
              << route.size() << " points" << std::endl;
}

int main() {
    // Create a small example of JSON data
    nlohmann::json data = {
        {"type", "node"},
        {"id", 12345},
        {"lat", 41.807},
        {"lon", -72.252}
    };

    // Verify that C++ can read the values
    assert(data["type"] == "node");
    assert(data["id"] == 12345);

    std::cout << "JSON library working!" << std::endl;

    pf::LatLon location{41.807, -72.252};

    pf::OsmPoint point{12345, location};

    assert(point.osmId == 12345);
    assert(point.pos.lat == 41.807);
    assert(point.pos.lon == -72.252);

    std::cout << "GeoTypes working!" << std::endl;


    auto map = pf::OsmLoader::parse(
        "data/uconn_storrs_roads.json"
    );

    assert(map.has_value());

    std::cout << "Nodes loaded: "
            << map->points.size()
            << std::endl;
    std::cout << "Roads loaded: "
          << map->roads.size()
          << std::endl;

    assert(!map->roads.empty());


    std::unordered_set<long long> nodeIds;

    // Store every existing node ID
    for (const auto& point : map->points) {
        nodeIds.insert(point.osmId);
    }

    // Count roads that reference missing nodes
    int invalidRoads = 0;

    for (const auto& road : map->roads) {
        for (long long id : road.pointIds) {
            if (nodeIds.count(id) == 0) {
                invalidRoads++;
                break;
            }
        }
    }

    std::cout << "Invalid roads: "
            << invalidRoads << std::endl;

    assert(invalidRoads == 0);


    const std::unordered_set<std::string> allowedTypes = {
        "footway", "path", "pedestrian", "steps",
        "residential", "living_street", "unclassified",
        "service", "tertiary", "secondary", "primary"
    };

    int invalidTypes = 0;

    for (const auto& road : map->roads) {
        if (allowedTypes.count(road.type) == 0) {
            invalidTypes++;
        }
    }

    std::cout << "Invalid highway types: "
            << invalidTypes << std::endl;

    assert(invalidTypes == 0);


    // Test files go in the system temp folder, so the test works from any build folder
    const std::string invalidPath =
        (std::filesystem::temp_directory_path() / "invalid_osm.json").string();
    const std::string missingNodePath =
        (std::filesystem::temp_directory_path() / "missing_node_osm.json").string();

    {
        // Create a deliberately broken JSON file
        std::ofstream file(invalidPath);
        file << "{\"elements\": [";
    }

    // Try to read the broken file
    auto invalidMap = pf::OsmLoader::parse(
        invalidPath
    );

    // The parser should reject it
    assert(!invalidMap.has_value());

    std::cout << "Malformed JSON test passed!" << std::endl;



    {
        std::ofstream file(missingNodePath);

        file << R"({
            "elements": [
                {"type": "node", "id": 101, "lat": 41.8, "lon": -72.2},
                {"type": "node", "id": 102, "lat": 41.9, "lon": -72.3},

                {
                    "type": "way",
                    "id": 500,
                    "nodes": [101, 102],
                    "tags": {"highway": "residential"}
                },

                {
                    "type": "way",
                    "id": 501,
                    "nodes": [101, 999],
                    "tags": {"highway": "residential"}
                }
            ]
        })";
    }

    auto testMap = pf::OsmLoader::parse(
        missingNodePath
    );

    assert(testMap.has_value());

    std::cout << "Test nodes: "
            << testMap->points.size() << std::endl;

    std::cout << "Test roads: "
            << testMap->roads.size() << std::endl;

    assert(testMap->points.size() == 2);
    assert(testMap->roads.size() == 1);

    std::cout << "Missing node test passed!" << std::endl;


    std::unordered_map<long long, std::vector<long long>> neighbors;

    // Connect consecutive points belonging to each road
    for (const auto& road : map->roads) {
        for (long long id : road.pointIds) {
            neighbors.try_emplace(id);
        }

        for (size_t i = 1; i < road.pointIds.size(); i++) {
            long long a = road.pointIds[i - 1];
            long long b = road.pointIds[i];

            neighbors[a].push_back(b);
            neighbors[b].push_back(a);
        }
    }

    // Find the connected road groups using BFS
    std::unordered_set<long long> visited;
    size_t largestComponent = 0;
    int components = 0;

    for (const auto& entry : neighbors) {
        long long start = entry.first;

        if (visited.count(start) != 0) {
            continue;
        }

        components++;
        size_t componentSize = 0;

        std::queue<long long> q;
        q.push(start);
        visited.insert(start);

        while (!q.empty()) {
            long long current = q.front();
            q.pop();
            componentSize++;

            for (long long next : neighbors.at(current)) {
                if (visited.insert(next).second) {
                    q.push(next);
                }
            }
        }

        if (componentSize > largestComponent) {
            largestComponent = componentSize;
        }
    }

    std::cout << "Connected road groups: "
            << components << std::endl;

    std::cout << "Largest connected group: "
            << largestComponent << " nodes" << std::endl;

    std::cout << "Nodes used by roads: "
            << neighbors.size() << std::endl;

    assert(largestComponent > 1);

    testRoadGraphBuilder();
    testCampusGraph();
    testKnownRoute();
    return 0;
}
