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

    return 0;
}
