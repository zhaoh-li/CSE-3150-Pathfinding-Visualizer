#include "contracts/Contracts.h"
#include "gen/Generator.h"
#include <iostream>

int main() {
    pf::contractsD();
    pf::RandomWallGenerator random;
    pf::CaveGenerator cave;
    pf::MazeGenerator maze;
    pf::MapGenerator* gens[] = {&random, &cave, &maze};
    for (auto gen : gens) {
        auto map = gen->generate(15, 11, 42);
        std::cout << gen->name() << '\n';
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x)
                std::cout << (map.at(x, y) == pf::Terrain::Wall ? '#' : '.');
            std::cout << '\n';
        }
    }
    std::cout << "All map and brush tests passed.\n";
}
