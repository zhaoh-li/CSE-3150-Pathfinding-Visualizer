#pragma once
#include "Map.h"
#include <string>

namespace pf {
class MapGenerator {
public:
    virtual ~MapGenerator() = default;
    virtual std::string name() const = 0;
    virtual Map generate(int w, int h, unsigned seed) = 0;
};
class RandomWallGenerator : public MapGenerator {
public:
    std::string name() const override;
    Map generate(int w, int h, unsigned seed) override;
private:
    float wallChance_ = 0.25f;
};
class CaveGenerator : public MapGenerator {
public:
    std::string name() const override;
    Map generate(int w, int h, unsigned seed) override;
private:
    int smoothingPasses_ = 4;
};
class MazeGenerator : public MapGenerator {
public:
    std::string name() const override;
    Map generate(int w, int h, unsigned seed) override;
};
}
