#include "App.h"

#include "Colors.h"
#include "Layout.h"
#include "core/Algorithm.h"
#include "imgui.h"
#include "raylib.h"
#include "rlImGui.h"

namespace pf {

namespace {
// 60 x 45 cells at 16 px fill the 960 x 720 map area exactly
constexpr int kMapCols = 60;
constexpr int kMapRows = 45;
}  // namespace

void App::run() {
    InitWindow(kWindowW, kWindowH, "Pathfinding Visualizer");
    SetTargetFPS(60);
    rlImGuiSetup(true);                            // true = ImGui's dark theme

    generator_ = std::make_unique<RandomWallGenerator>();
    newGridMap();

    while (!WindowShouldClose()) {
        handleInput();
        update();
        draw();
    }

    rlImGuiShutdown();
    CloseWindow();
}

void App::newGridMap() {
    map_ = generator_->generate(kMapCols, kMapRows, seed_++);
    // Week 1: start and goal are the fixed inside corners, always open
    map_.set(1, 1, Terrain::Grass);
    map_.set(kMapCols - 2, kMapRows - 2, Terrain::Grass);
    graph_ = map_.toGraph();
    start_ = graph_.id(1, 1);
    goal_ = graph_.id(kMapCols - 2, kMapRows - 2);
}

void App::handleInput() {
    // The camera only reacts when the mouse is over the map, not over the panel
    const bool overPanel = ImGui::GetIO().WantCaptureMouse || GetMouseX() >= kMapW;
    if (!overPanel) renderer_.updateCamera();
}

void App::update() {
    if (settings_.newMap) newGridMap();
    // Temporary (until part 5 wires up the search): log the other controls to check they respond
    if (settings_.reset) TraceLog(LOG_INFO, "UI: Reset");
    if (settings_.stepOnce) TraceLog(LOG_INFO, "UI: Step");
    static bool lastPlaying = false;
    static std::string lastAlgorithm;
    if (settings_.playing != lastPlaying) TraceLog(LOG_INFO, "UI: %s", settings_.playing ? "Play" : "Pause");
    if (settings_.algorithm != lastAlgorithm) TraceLog(LOG_INFO, "UI: algorithm = %s", settings_.algorithm.c_str());
    lastPlaying = settings_.playing;
    lastAlgorithm = settings_.algorithm;
}

void App::draw() {
    BeginDrawing();
    ClearBackground(kMapBackground);

    renderer_.beginWorld();                        // map space, clipped to the map area
    renderer_.drawMap(map_);
    renderer_.drawMarkers(graph_, start_, goal_);
    renderer_.endWorld();

    rlImGuiBegin();
    settings_ = ui_.draw(RunStats{}, PathfinderFactory::names());   // the search's stats arrive in part 5
    rlImGuiEnd();

    EndDrawing();
}

}
