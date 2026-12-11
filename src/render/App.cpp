#include "App.h"

#include "Layout.h"
#include "imgui.h"
#include "raylib.h"
#include "rlImGui.h"

namespace pf {

void App::run() {
    InitWindow(kWindowW, kWindowH, "Pathfinding Visualizer");
    SetTargetFPS(60);
    rlImGuiSetup(true);                            // true = ImGui's dark theme

    while (!WindowShouldClose()) {
        handleInput();
        update();
        draw();
    }

    rlImGuiShutdown();
    CloseWindow();
}

void App::handleInput() {}

void App::update() {}

void App::draw() {
    BeginDrawing();
    ClearBackground(Color{30, 30, 36, 255});       // the map area's background

    rlImGuiBegin();
    // The control panel: pinned to the right edge, full height, can't be moved or resized.
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(kMapW), 0.0f));
    ImGui::SetNextWindowSize(ImVec2(static_cast<float>(kPanelW), static_cast<float>(kWindowH)));
    ImGui::Begin("Pathfinding Visualizer", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::TextDisabled("Controls arrive in the next parts.");
    ImGui::End();
    rlImGuiEnd();

    EndDrawing();
}

}
