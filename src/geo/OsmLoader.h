#pragma once

#include "GeoTypes.h"
#include "RoadGraphBuilder.h"
#include <optional>
#include <string>
#include <vector>

namespace pf {

struct OsmRoad {
    std::vector<long long> pointIds;
    std::string type, name;
    bool oneWay;
};

struct OsmData {
    std::vector<OsmPoint> points;
    std::vector<OsmRoad> roads;
};

class OsmLoader {
public:
    static std::optional<OsmData> parse(const std::string& path);
    // parse() + RoadGraphBuilder; nothing on a bad file or when no roads are left in this mode
    static std::optional<RoadMap> load(const std::string& path, TravelMode mode);   // W3  replaces the W2 line;
                                                                                     //     also reads places.json
private:
    static void addPlaces(RoadMap& map, const std::string& placesPath);          // W3  next to the road file
};

}
