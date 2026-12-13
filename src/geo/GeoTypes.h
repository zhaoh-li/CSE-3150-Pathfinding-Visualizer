#pragma once

namespace pf {

struct LatLon {
    double lat, lon;
};

struct OsmPoint {
    long long osmId;
    LatLon pos;
};

enum class TravelMode { Walk, Drive };              // W3

}
