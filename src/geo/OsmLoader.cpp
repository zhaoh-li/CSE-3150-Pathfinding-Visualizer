#include "OsmLoader.h"
#include "Places.h"
#include <filesystem>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <fstream>
#include <nlohmann/json.hpp>

namespace pf {

std::optional<OsmData> OsmLoader::parse(const std::string& path) {

    // Open the JSON file
    std::ifstream file(path);

    // Return nothing if the file cannot be opened
    if (!file.is_open()) {
        return std::nullopt;
    }

    try {
        // Read the JSON contents
        nlohmann::json jsonData;
        file >> jsonData;

        // Check that the file has an elements array
        if (!jsonData.is_object() ||
            !jsonData.contains("elements") ||
            !jsonData["elements"].is_array()) {
            return std::nullopt;
        }


        OsmData result;

        // Go through every element in the JSON file
    for (const auto& element : jsonData["elements"]) {

        // value() and at() report a missing field as an error the catch below handles;
        // element["x"] on a missing field would abort the program instead
        const std::string type = element.value("type", std::string{});

        if (type == "node") {
            OsmPoint point;

            point.osmId = element.at("id").get<long long>();
            point.pos.lat = element.at("lat").get<double>();
            point.pos.lon = element.at("lon").get<double>();

            result.points.push_back(point);
        }

        else if (type == "way") {

            // Only process roads with the required information
            if (!element.contains("nodes") ||
                !element["nodes"].is_array() ||
                !element.contains("tags") ||
                !element["tags"].is_object() ||
                !element["tags"].contains("highway")) {
                continue;
            }

            OsmRoad road;

            // Read the IDs of the nodes forming this road
            road.pointIds =
                element["nodes"].get<std::vector<long long>>();

            // Read the road's properties
            const auto& tags = element["tags"];

            road.type = tags["highway"].get<std::string>();
            road.name = tags.value("name", std::string{});

            std::string direction = tags.value("oneway", std::string{});

            road.oneWay =
                direction == "yes" ||
                direction == "true" ||
                direction == "1" ||
                direction == "-1";

            // -1 means traffic runs opposite to the listed node order
            if (direction == "-1") {
                std::reverse(road.pointIds.begin(), road.pointIds.end());
            }

            result.roads.push_back(road);
        }
    }

    std::unordered_set<long long> nodeIds;

    // Collect every valid geographical node ID
    for (const auto& point : result.points) {
        nodeIds.insert(point.osmId);
    }

    // Create a new collection for valid roads only
    std::vector<OsmRoad> validRoads;

    for (const auto& road : result.roads) {
        bool isValid = true;

        // Check that every referenced node exists
        for (long long id : road.pointIds) {
            if (nodeIds.count(id) == 0) {
                isValid = false;
                break;
            }
        }

        // Keep the road only if all its nodes exist
        if (isValid) {
            validRoads.push_back(road);
        }
    }

    // Replace the original roads with valid roads
    result.roads.swap(validRoads);

        return result;


    } catch (const nlohmann::json::exception&) {
        return std::nullopt;
    }
}

// places.json sits next to the road file: [{"name": "Library", "lat": 41.80, "lon": -72.25}, ...].
// A missing or broken file just means no places; the roads still load.
void OsmLoader::addPlaces(RoadMap& map, const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) return;
    try {
        const nlohmann::json list = nlohmann::json::parse(file);
        std::vector<std::pair<std::string, LatLon>> read;   // read every entry before snapping any,
        for (const auto& entry : list)                       // so a broken file adds nothing
            read.push_back({entry.at("name").get<std::string>(),
                            {entry.at("lat").get<double>(), entry.at("lon").get<double>()}});
        Places places;
        for (const auto& [name, where] : read) places.add(map, name, where);
    } catch (const nlohmann::json::exception&) {
        // broken file: no places
    }
}

std::optional<RoadMap> OsmLoader::load(const std::string& path, TravelMode mode) {
    std::optional<OsmData> data = parse(path);
    if (!data) return std::nullopt;

    std::unordered_map<long long, LatLon> position;
    for (const OsmPoint& p : data->points) position[p.osmId] = p.pos;

    RoadGraphBuilder builder(mode);
    for (const OsmRoad& road : data->roads) {
        std::vector<OsmPoint> points;
        for (long long id : road.pointIds) points.push_back({id, position.at(id)});  // parse() checked they exist
        builder.addRoad(points, road.oneWay, road.type, road.name);
    }
    RoadMap map = builder.build();
    if (map.graph.nodeCount() == 0) return std::nullopt;
    addPlaces(map, (std::filesystem::path(path).parent_path() / "places.json").string());
    return map;
}

}
