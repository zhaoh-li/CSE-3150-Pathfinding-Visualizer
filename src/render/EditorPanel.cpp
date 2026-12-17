#include "EditorPanel.h"
#include "imgui.h"

#include <algorithm>
#include <vector>

namespace pf {

namespace {
constexpr float kRoadClickMeters = 15.0f;     // how close a click must be to a road to toggle it

// The place at `node`, or "-" if the marker was put somewhere else
const char* placeAt(const std::vector<std::string>& names, const RoadMap& m, NodeId node) {
    for (const std::string& name : names)
        if (m.places.at(name) == node) return name.c_str();
    return "-";
}
}  // namespace

void EditorPanel::drawBrushControls(TerrainBrush& brush) {
    const char* labels[] = {"Grass", "Mud", "Water", "Wall"};
    const Terrain terrains[] = {Terrain::Grass, Terrain::Mud, Terrain::Water, Terrain::Wall};
    ImGui::Combo("Terrain", &terrainIndex_, labels, 4);
    ImGui::SliderInt("Brush radius", &radius_, 0, 10);
    brush.setTerrain(terrains[terrainIndex_]);
    brush.setRadius(radius_);
}

bool EditorPanel::drawFileButtons(Map& m) {
    ImGui::InputText("File", fileName_, sizeof(fileName_));
    bool changed = false;
    if (ImGui::Button("Save map")) fileMessage_ = MapIO::save(m, fileName_) ? "Saved" : "Couldn't save the file";
    ImGui::SameLine();
    if (ImGui::Button("Load map")) {
        if (std::optional<Map> loaded = MapIO::load(fileName_)) {
            m = std::move(*loaded);
            fileMessage_ = "Loaded";
            changed = true;
        } else {
            fileMessage_ = "Couldn't load that file";
        }
    }
    if (!fileMessage_.empty()) ImGui::TextDisabled("%s", fileMessage_.c_str());
    return changed;
}

bool EditorPanel::drawPlacePicker(const RoadMap& m, NodeId& start, NodeId& goal) {
    if (m.places.empty()) {
        ImGui::TextDisabled("No named places on this map");
        return false;
    }
    std::vector<std::string> names;
    for (const auto& entry : m.places) names.push_back(entry.first);
    std::sort(names.begin(), names.end());

    bool changed = false;
    auto picker = [&](const char* label, NodeId& node) {
        if (!ImGui::BeginCombo(label, placeAt(names, m, node))) return;
        for (const std::string& name : names) {
            const NodeId id = m.places.at(name);
            if (ImGui::Selectable(name.c_str(), id == node) && id != node) {
                node = id;
                changed = true;
            }
        }
        ImGui::EndCombo();
    };
    picker("From", start);
    picker("To", goal);
    return changed;
}

void EditorPanel::drawRouteStats(const RoadMap& m, const Path& p, TravelMode mode) const {
    if (p.empty()) {
        ImGui::TextDisabled("No route yet");
        return;
    }
    const RouteStats s = places_.describe(m, p, mode);
    if (s.meters < 1000) ImGui::Text("Distance: %.0f m", s.meters);
    else ImGui::Text("Distance: %.2f km", s.meters / 1000);
    ImGui::Text("Time: %.1f min %s", s.seconds / 60, mode == TravelMode::Walk ? "walking" : "driving");
    std::string via;
    for (const std::string& street : s.streets) via += (via.empty() ? "" : ", ") + street;
    ImGui::TextWrapped("Via: %s", via.c_str());

    // W4: E's turn-by-turn steps, folded away by default so the panel stays short. Every step is
    // shown as E gives it, even 2 m of stairs, so the list always matches the map.
    if (!s.steps.empty() && ImGui::TreeNode("##directions", "Directions (%zu steps)", s.steps.size())) {
        for (const DirectionStep& step : s.steps) {
            if (step.meters < 1000) ImGui::BulletText("%s  %.0f m", step.street.c_str(), step.meters);
            else ImGui::BulletText("%s  %.2f km", step.street.c_str(), step.meters / 1000);
        }
        ImGui::TreePop();
    }
}

// W4: Undo / Redo for painting, greyed out when there's nothing to undo or redo
bool EditorPanel::drawUndoButtons(EditHistory& h, Map& m) {
    bool changed = false;
    ImGui::BeginDisabled(!h.canUndo());
    if (ImGui::Button("Undo")) changed = h.undo(m);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!h.canRedo());
    if (ImGui::Button("Redo")) changed = h.redo(m);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::TextDisabled("Ctrl+Z / Ctrl+Y");
    return changed;
}

bool EditorPanel::handleRoadClick(RoadMap& m, Vector2 world) {
    const auto road = roads_.roadAt(m.graph, world.x, world.y, kRoadClickMeters);
    if (!road) return false;
    roads_.setRoadBlocked(m.graph, road->first, road->second, !m.graph.isEdgeBlocked(road->first, road->second));
    return true;
}

}
