#pragma once
#include "raylib.h"

namespace pf {

// Every color the map and the panel's legend use, in one place.
// Terrain
constexpr Color kGrass{120, 190, 110, 255};
constexpr Color kMud{140, 100, 60, 255};
constexpr Color kWater{70, 130, 200, 255};
constexpr Color kWall{35, 35, 40, 255};
// Search states, drawn over the terrain (translucent, so the terrain still shows)
constexpr Color kFrontier{250, 210, 60, 170};
constexpr Color kVisited{150, 90, 200, 120};
constexpr Color kPathColor{255, 140, 0, 230};
// Markers and grid
constexpr Color kStart{40, 200, 80, 255};
constexpr Color kGoal{220, 50, 50, 255};
constexpr Color kStop{255, 255, 255, 255};
constexpr Color kStopText{20, 20, 24, 255};
constexpr Color kRouteLine{255, 255, 255, 230};
constexpr Color kTreeEdge{255, 255, 255, 200};          // MST edges
constexpr Color kLineOutline{20, 20, 24, 255};          // dark edge under routes and legs
// Road maps
constexpr Color kRoad{170, 170, 180, 255};
constexpr Color kFootpath{95, 95, 108, 255};            // dimmer and thinner than roads
constexpr Color kBlockedRoad{230, 40, 40, 255};
constexpr Color kCreditText{235, 235, 235, 255};
constexpr Color kLabelBackground{0, 0, 0, 200};          // W4  on-map text boxes (credit, race labels)
constexpr Color kRaceDivider{200, 200, 210, 255};       // W4  the lines between the race tiles
// One color per waypoint leg, repeating
constexpr Color kLegColors[] = {{255, 140, 0, 255}, {0, 200, 220, 255}, {230, 70, 200, 255},
                                {120, 220, 60, 255}, {255, 220, 40, 255}};
constexpr Color kGridLine{0, 0, 0, 45};
constexpr Color kMapBackground{30, 30, 36, 255};
// Panel text
constexpr Color kPanelAlert{255, 115, 105, 255};        // messages and "no route": kGoal is too dark on the panel
constexpr Color kPanelHint{175, 175, 185, 255};         // greyed-out text and hints (ImGui's default is too dim)

}
