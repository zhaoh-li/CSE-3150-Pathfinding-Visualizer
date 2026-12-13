#include "MapIO.h"

#include <fstream>
#include <sstream>

namespace pf {

namespace {
char symbolOf(Terrain t) {
    switch (t) {
        case Terrain::Mud:   return 'm';
        case Terrain::Water: return 'w';
        case Terrain::Wall:  return '#';
        default:             return '.';
    }
}

std::optional<Terrain> terrainOf(char c) {
    switch (c) {
        case '.': return Terrain::Grass;
        case 'm': return Terrain::Mud;
        case 'w': return Terrain::Water;
        case '#': return Terrain::Wall;
        default:  return std::nullopt;
    }
}

// Lines written on Windows end in "\r\n"; drop the '\r' so the files work everywhere
void trimLineEnd(std::string& line) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
}
}  // namespace

bool MapIO::save(const Map& m, const std::string& path) {
    std::ofstream file(path);
    if (!file) return false;
    file << m.width() << ' ' << m.height() << '\n';
    for (int y = 0; y < m.height(); ++y) {
        for (int x = 0; x < m.width(); ++x) file << symbolOf(m.at(x, y));
        file << '\n';
    }
    return static_cast<bool>(file);
}

std::optional<Map> MapIO::load(const std::string& path) {
    std::ifstream file(path);
    if (!file) return std::nullopt;

    // Header: exactly two positive numbers
    std::string line;
    if (!std::getline(file, line)) return std::nullopt;
    trimLineEnd(line);
    std::istringstream header(line);
    int width = 0, height = 0;
    std::string extra;
    if (!(header >> width >> height) || (header >> extra) || width <= 0 || height <= 0) return std::nullopt;

    // One line per row, each exactly `width` known characters
    Map map(width, height);
    for (int y = 0; y < height; ++y) {
        if (!std::getline(file, line)) return std::nullopt;      // too few rows
        trimLineEnd(line);
        if (static_cast<int>(line.size()) != width) return std::nullopt;
        for (int x = 0; x < width; ++x) {
            const std::optional<Terrain> t = terrainOf(line[x]);
            if (!t) return std::nullopt;
            map.set(x, y, *t);
        }
    }

    // Only empty lines may follow
    while (std::getline(file, line)) {
        trimLineEnd(line);
        if (!line.empty()) return std::nullopt;
    }
    return map;
}

}
