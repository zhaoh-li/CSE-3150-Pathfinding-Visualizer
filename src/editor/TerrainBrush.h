#pragma once
#include "gen/Map.h"

namespace pf {
class TerrainBrush {
public:
    void setTerrain(Terrain t);
    void setRadius(int r);
    void paint(Map& m, int x, int y);
private:
    Terrain terrain_ = Terrain::Wall;
    int radius_ = 0;
};
}
