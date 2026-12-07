#include "EditorPanel.h"
#include "imgui.h"

namespace pf {
void EditorPanel::drawBrushControls(TerrainBrush& brush) {
    const char* labels[] = {"Grass", "Mud", "Water", "Wall"};
    const Terrain terrains[] = {Terrain::Grass, Terrain::Mud, Terrain::Water, Terrain::Wall};
    ImGui::Combo("Terrain", &terrainIndex_, labels, 4);
    ImGui::SliderInt("Brush radius", &radius_, 0, 10);
    brush.setTerrain(terrains[terrainIndex_]);
    brush.setRadius(radius_);
}
}
