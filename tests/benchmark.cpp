// The benchmark for the report (owner: D). Not a test: run it by hand, from a Release build:
//   cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release -DPF_BUILD_GRAPHICS=OFF
//   cmake --build build-release --target benchmark
//   ./build-release/tests/benchmark [maps] [size]      (default: 100 maps of 61 x 61)
// The size should be odd: mazes only have corridors on odd rows and columns, so with an even
// size the goal corner would be walled off on every maze.
#include "editor/Benchmark.h"
#include "gen/Generator.h"

#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    const int maps = argc > 1 ? std::atoi(argv[1]) : 100;
    const int size = argc > 2 ? std::atoi(argv[2]) : 61;
    if (maps < 1 || size < 5) {
        std::fprintf(stderr, "usage: benchmark [maps >= 1] [size >= 5]\n");
        return 1;
    }
#ifndef NDEBUG
    std::printf("Note: this is a Debug build, so times are slower than they should be. Use Release.\n\n");
#endif
    pf::RandomWallGenerator random;
    pf::CaveGenerator cave;
    pf::MazeGenerator maze;
    for (pf::MapGenerator* gen : {static_cast<pf::MapGenerator*>(&random), static_cast<pf::MapGenerator*>(&cave),
                                  static_cast<pf::MapGenerator*>(&maze)}) {
        std::printf("### %s: %d maps of %d x %d\n\n", gen->name().c_str(), maps, size, size);
        pf::Benchmark::print(pf::Benchmark().run(*gen, maps, size));
        std::printf("\n");
    }
}
