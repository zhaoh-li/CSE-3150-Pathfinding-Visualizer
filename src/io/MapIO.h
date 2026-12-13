#pragma once
#include "gen/Map.h"
#include <optional>
#include <string>

namespace pf {

// File format (text): first line "width height", then one line per row, one character per cell:
// '.' grass, 'm' mud, 'w' water, '#' wall.
// Gives nothing for a missing file, the wrong size, an unknown character, or extra non-empty lines after the last row.
class MapIO {                                          // W3  uses only Map's public functions
public:
    static bool save(const Map& m, const std::string& path);   // false if the file can't be written
    static std::optional<Map> load(const std::string& path);
};

}
