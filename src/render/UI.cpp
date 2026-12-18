#include "UI.h"

#include "Colors.h"
#include "Layout.h"
#include "RaceView.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <string>

namespace pf {

namespace {
ImVec4 toImGui(Color c) {
    return ImVec4(c.r / 255.0f, c.g / 255.0f, c.b / 255.0f, c.a / 255.0f);
}

ImGuiStyle baseStyle;        // the style at scale 1; every scale starts again from it

// Grey hint text that wraps at the panel edge instead of running off it
void hint(const char* text) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("%s", text);
    ImGui::PopStyleColor();
}

// One row of the legend: a small color square and its label.
// The square gets its own ID scope: ImGui identifies widgets by label, so a square labelled
// "Start" or "Goal" would clash with the Mouse section's radio buttons of the same name.
void legendItem(const char* label, Color c, float scale) {
    ImGui::PushID(label);
    ImGui::ColorButton("##color", toImGui(c),
                       ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoDragDrop |
                           ImGuiColorEditFlags_AlphaPreview,
                       ImVec2(14 * scale, 14 * scale));
    ImGui::PopID();
    ImGui::SameLine();
    ImGui::TextUnformatted(label);
}
}  // namespace

void UI::setupStyle() {
    ImGui::GetStyle().Colors[ImGuiCol_TextDisabled] = toImGui(kPanelHint);
    baseStyle = ImGui::GetStyle();
}

// ScaleAllSizes multiplies, so it always starts again from the scale-1 style
void UI::applyScale(float scale) {
    scale_ = scale;
    ImGuiStyle& style = ImGui::GetStyle();
    style = baseStyle;
    style.ScaleAllSizes(scale);
    style.FontScaleMain = scale;
}

void UI::setLegs(std::vector<std::string> labels) {
    legs_ = std::move(labels);
    if (clickedLeg_ >= static_cast<int>(legs_.size())) clickedLeg_ = -1;   // never point past the list
}

UI::Settings UI::draw(const RunStats& stats, const std::vector<std::string>& algorithmNames,
                      const std::vector<std::string>& modeNames) {
    // Buttons are one-frame events: clear them before reading this frame's clicks
    settings_.newMap = settings_.reset = settings_.stepOnce = settings_.clearStops = settings_.solve = false;
    const bool race = (settings_.mode == "Race");                // W4: two algorithms side by side
    const bool animated = (settings_.mode == "Shortest path") || race;   // the modes that step and play

    // Pinned to the right edge at full height; set every frame, so it follows a resized window
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(mapWidth()), 0.0f));
    ImGui::SetNextWindowSize(ImVec2(static_cast<float>(panelWidth()), static_cast<float>(mapHeight())));
    ImGui::Begin("Pathfinding Visualizer", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);

    ImGui::SeparatorText("Mode");
    if (ImGui::BeginCombo("##mode", settings_.mode.c_str())) {
        for (const std::string& name : modeNames) {
            const bool selected = (name == settings_.mode);
            if (ImGui::Selectable(name.c_str(), selected)) settings_.mode = name;
            if (selected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    std::vector<std::string>& racers = settings_.racers;
    auto isRacing = [&](const std::string& name) { return std::find(racers.begin(), racers.end(), name) != racers.end(); };
    if (!race) {
        ImGui::SeparatorText("Algorithm");
        if (ImGui::BeginCombo("##algorithm", settings_.algorithm.c_str())) {
            for (const std::string& name : algorithmNames) {
                const bool selected = (name == settings_.algorithm);
                if (ImGui::Selectable(name.c_str(), selected)) settings_.algorithm = name;
                if (selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
    } else {
        // W4: one box per algorithm, two per row. With only 2 ticked, those can't be unticked,
        // so there's always a race. The list is rebuilt in the panel's order, which is the tile order.
        ImGui::SeparatorText("Algorithms to race");
        if (ImGui::BeginTable("##racers", 2)) {
            for (const std::string& name : algorithmNames) {
                ImGui::TableNextColumn();
                bool on = isRacing(name);
                ImGui::BeginDisabled(on && racers.size() <= 2);
                if (ImGui::Checkbox(name.c_str(), &on)) {
                    std::vector<std::string> next;
                    for (const std::string& n : algorithmNames)
                        if (n == name ? on : isRacing(n)) next.push_back(n);
                    racers = std::move(next);
                }
                ImGui::EndDisabled();
            }
            ImGui::EndTable();
        }
    }
    // Only A* uses the weight; the slider stays visible (and keeps its value) but is greyed out otherwise
    ImGui::BeginDisabled(race ? !isRacing("A*") : settings_.algorithm != "A*");
    ImGui::SliderFloat("A* weight", &settings_.weight, 0.0f, 5.0f, "%.2f");
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("0 = Dijkstra, 1 = A* (cheapest route), above 1 = faster, maybe costlier");

    ImGui::SeparatorText("Playback");
    if (animated) {
        if (ImGui::Button(settings_.playing ? "Pause" : "Play", ImVec2(80 * scale_, 0)))
            settings_.playing = !settings_.playing;
    } else if (ImGui::Button("Solve", ImVec2(80 * scale_, 0))) {
        settings_.solve = true;                          // problem modes solve all at once
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!animated);
    if (ImGui::Button("Step", ImVec2(80 * scale_, 0))) settings_.stepOnce = true;
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Reset", ImVec2(80 * scale_, 0))) settings_.reset = true;
    ImGui::BeginDisabled(!animated);
    ImGui::SliderFloat("Steps / sec", &settings_.speed, 1.0f, 200.0f, "%.0f",
                       ImGuiSliderFlags_Logarithmic);
    ImGui::EndDisabled();

    ImGui::SeparatorText("Map");
    const char* sources[] = {"Grid", "Campus (walking)", "Campus (driving)"};
    int source = static_cast<int>(settings_.source);
    if (ImGui::Combo("Source", &source, sources, 3)) settings_.source = static_cast<MapSource>(source);
    const bool grid = settings_.source == MapSource::Grid;
    if (grid) {
        if (ImGui::BeginCombo("##maptype", settings_.mapType.c_str())) {
            for (const std::string& name : mapTypes_) {
                const bool selected = (name == settings_.mapType);
                if (ImGui::Selectable(name.c_str(), selected) && !selected) {
                    settings_.mapType = name;
                    settings_.newMap = true;                 // a different type means a new map straight away
                }
                if (selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button("New map", ImVec2(-1, 0))) settings_.newMap = true;
        if (gridTools_) gridTools_();                // D's save / load buttons
    } else if (roadTools_) {
        roadTools_();                                // D's From / To place picker
    }

    ImGui::SeparatorText("Mouse");
    if (!grid && settings_.tool == MouseTool::Paint) settings_.tool = MouseTool::Start;       // no painting roads
    if (grid && settings_.tool == MouseTool::BlockRoad) settings_.tool = MouseTool::Start;    // no roads to block
    int tool = static_cast<int>(settings_.tool);
    ImGui::RadioButton("Start", &tool, static_cast<int>(MouseTool::Start));
    ImGui::SameLine();
    ImGui::RadioButton("Goal", &tool, static_cast<int>(MouseTool::Goal));
    ImGui::SameLine();
    if (grid) ImGui::RadioButton("Paint", &tool, static_cast<int>(MouseTool::Paint));
    else ImGui::RadioButton("Block road", &tool, static_cast<int>(MouseTool::BlockRoad));
    settings_.tool = static_cast<MouseTool>(tool);
    if (!grid && settings_.tool == MouseTool::BlockRoad) {
        hint("Click a road to block it; click again to open it. Shift-click: add a stop.");
    } else if (!grid) {
        hint("Left-click: the nearest road point. Shift-click: add a stop.");
    } else if (settings_.tool == MouseTool::Paint) {
        hint("Drag to paint. Shift-click: add a stop.");
        if (brushSection_) brushSection_();          // D's terrain and radius controls
    } else {
        hint("Left-click: place it. Shift-click: add a stop.");
    }
    if (ImGui::Button("Clear stops", ImVec2(-1, 0))) settings_.clearStops = true;

    ImGui::SeparatorText("Stats");
    if (!message_.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, toImGui(kPanelAlert));
        ImGui::TextWrapped("%s", message_.c_str());   // wrapped: messages can be long
        ImGui::PopStyleColor();
    }
    const bool mst = settings_.mode == "MST";             // a tree, not a path
    const char* unit = grid ? "" : " s";                  // road maps are weighted in seconds
    switch (status_) {
        case SearchStatus::Ready:   ImGui::TextDisabled(animated ? "Ready: press Play or Step" : "Ready: press Solve"); break;
        case SearchStatus::Running: ImGui::TextColored(toImGui(kFrontier), "Running..."); break;
        case SearchStatus::Paused:  ImGui::TextColored(toImGui(kFrontier), "Paused"); break;
        case SearchStatus::Found:   ImGui::TextColored(toImGui(kStart), mst ? "Finished: tree built" : "Finished: path found"); break;
        case SearchStatus::NoRoute: ImGui::TextColored(toImGui(kPanelAlert), "Finished: no route"); break;
    }
    // W4 race mode: one row per racer instead of the usual lines
    if (race && !raceStats_.empty() &&
        ImGui::BeginTable("##race", 5, ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Algorithm");
        ImGui::TableSetupColumn("Place");
        ImGui::TableSetupColumn("Nodes");
        ImGui::TableSetupColumn("Cost");
        ImGui::TableSetupColumn("Time (us)");
        ImGui::TableHeadersRow();
        for (const RaceRow& r : raceStats_) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(r.name.c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(r.place >= 1 ? ordinal(r.place).c_str() : "-");
            ImGui::TableNextColumn();
            ImGui::Text("%d", r.stats.nodesExpanded);
            ImGui::TableNextColumn();
            if (!r.done) ImGui::TextDisabled("-");
            else if (r.place == 0) ImGui::TextColored(toImGui(kPanelAlert), "none");
            else if (r.cheapest) ImGui::TextColored(toImGui(kFrontier), "%ld%s", std::lround(r.stats.pathCost), unit);
            else ImGui::Text("%ld%s", std::lround(r.stats.pathCost), unit);
            ImGui::TableNextColumn();
            ImGui::Text("%ld", std::lround(r.stats.micros));
        }
        ImGui::EndTable();
    } else {
        const bool found = (status_ == SearchStatus::Found);    // cost and length only mean something then
        if (stats.nodesExpanded >= 0) ImGui::Text("Nodes expanded: %d", stats.nodesExpanded);
        else ImGui::TextDisabled("Nodes expanded: -");
        ImGui::Text("Search time:    %.0f us", stats.micros);           // us = microseconds
        if (found) {
            ImGui::Text(mst ? "Tree cost:      %.0f%s" : "Path cost:      %.0f%s", static_cast<double>(stats.pathCost), unit);
            if (mst) ImGui::Text("Tree edges:     %d", stats.pathLength);
            else ImGui::Text("Path length:    %d steps", stats.pathLength);
        } else {
            ImGui::TextDisabled(mst ? "Tree cost:      -" : "Path cost:      -");
            ImGui::TextDisabled(mst ? "Tree edges:     -" : "Path length:    -");
        }
    }

    if (!grid && routeStats_) routeStats_();             // D's distance, time and streets

    // One row per leg, in its map color. Hovering a row highlights that leg; clicking keeps it.
    int hoveredLeg = -1;
    if (!legs_.empty() && !mst) {
        ImGui::SeparatorText("Legs");
        hint("Hover or click a leg to highlight it.");
        const int colors = static_cast<int>(sizeof(kLegColors) / sizeof(kLegColors[0]));
        for (int i = 0; i < static_cast<int>(legs_.size()); ++i) {
            ImGui::PushID(i);
            ImGui::ColorButton("##leg", toImGui(kLegColors[i % colors]),
                               ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoDragDrop, ImVec2(14 * scale_, 14 * scale_));
            ImGui::SameLine();
            if (ImGui::Selectable(legs_[i].c_str(), clickedLeg_ == i)) clickedLeg_ = (clickedLeg_ == i ? -1 : i);
            if (ImGui::IsItemHovered()) hoveredLeg = i;
            ImGui::PopID();
        }
    }
    settings_.highlightLeg = legs_.empty() ? -1 : (hoveredLeg >= 0 ? hoveredLeg : clickedLeg_);

    ImGui::SeparatorText("Legend");
    if (grid) {
        legendItem("Grass (cost 1)", kGrass, scale_);
        legendItem("Mud (cost 3)", kMud, scale_);
        legendItem("Water (cost 5)", kWater, scale_);
        legendItem("Wall", kWall, scale_);
    } else {
        legendItem("Road", kRoad, scale_);
        legendItem("Footpath", kFootpath, scale_);
        legendItem("Blocked road", kBlockedRoad, scale_);
    }
    legendItem("Start", kStart, scale_);
    legendItem("Goal", kGoal, scale_);
    legendItem("Frontier", kFrontier, scale_);
    legendItem("Visited", kVisited, scale_);
    legendItem("Path", kPathColor, scale_);

    ImGui::End();
    return settings_;
}

}
