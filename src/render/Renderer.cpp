#include "Renderer.h"

#include "Colors.h"
#include "Layout.h"
#include "imgui.h"
#include "raymath.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <string>
#include <utility>

namespace pf {

namespace {
constexpr float kMinZoom = 0.25f;
constexpr float kMaxZoom = 4.0f;
constexpr float kMaxRoadZoom = 24.0f;        // road maps need more: campus paths are a few meters apart
constexpr float kGridLineZoom = 2.0f;        // grid lines only once zoomed in this far
constexpr float kRoadMargin = 20.0f;         // empty border around a road map, in world pixels

// W4: on-map text (the credit, race labels) goes through ImGui's background layer, so it uses the
// panel's scalable font and stays sharp at any size. raylib's built-in font is a 10-pixel bitmap
// that blurs when stretched. Lines are drawn top to bottom on a dark box. Call inside the ImGui frame.
struct TextLine {
    std::string text;
    Color color;
};

ImU32 imColor(Color c) { return IM_COL32(c.r, c.g, c.b, c.a); }

// Returns the box's height, so a caller can place it from the bottom
float boxHeight(float size, std::size_t lines, float pad, float gap) {
    return static_cast<float>(lines) * (size + gap) - gap + 2 * pad;
}

void drawTextBox(ImVec2 corner, float size, const std::vector<TextLine>& lines) {
    const float pad = 0.4f * size, gap = 0.25f * size;
    ImFont* font = ImGui::GetFont();
    float w = 0;
    for (const TextLine& l : lines) w = std::max(w, font->CalcTextSizeA(size, FLT_MAX, 0.0f, l.text.c_str()).x);
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    dl->AddRectFilled(corner, ImVec2(corner.x + w + 2 * pad, corner.y + boxHeight(size, lines.size(), pad, gap)),
                      imColor(kLabelBackground), 0.2f * size);
    for (std::size_t i = 0; i < lines.size(); ++i)
        dl->AddText(font, size, ImVec2(corner.x + pad, corner.y + pad + static_cast<float>(i) * (size + gap)),
                    imColor(lines[i].color), lines[i].text.c_str());
}

Color terrainColor(Terrain t) {
    switch (t) {
        case Terrain::Grass: return kGrass;
        case Terrain::Mud:   return kMud;
        case Terrain::Water: return kWater;
        default:             return kWall;
    }
}
}  // namespace

void Renderer::drawMap(const Map& m) {
    for (int y = 0; y < m.height(); ++y)
        for (int x = 0; x < m.width(); ++x)
            DrawRectangleV(Vector2{x * cellSize_, y * cellSize_}, Vector2{cellSize_, cellSize_},
                           terrainColor(m.at(x, y)));

    // Thin grid lines once zoomed in, so single cells are easy to tell apart
    if (camera_.zoom >= kGridLineZoom) {
        const float w = m.width() * cellSize_, h = m.height() * cellSize_;
        const float thickness = 1.0f / camera_.zoom;     // one screen pixel at any zoom
        for (int x = 0; x <= m.width(); ++x)
            DrawLineEx(Vector2{x * cellSize_, 0}, Vector2{x * cellSize_, h}, thickness, kGridLine);
        for (int y = 0; y <= m.height(); ++y)
            DrawLineEx(Vector2{0, y * cellSize_}, Vector2{w, y * cellSize_}, thickness, kGridLine);
    }
}

// A new map of the same size keeps the current zoom and pan; anything else is fitted afresh
void Renderer::useGrid(const Map& m) {
    const Vector2 size{m.width() * cellSize_, m.height() * cellSize_};
    const bool refit = road_ || size.x != worldSize_.x || size.y != worldSize_.y;
    road_ = false;
    worldSize_ = size;
    if (refit) fitView();
}

// Largest zoom that shows the whole map, centred in the map area (one tile of it in race mode)
void Renderer::fitView() {
    const float w = static_cast<float>(viewWidth()), h = static_cast<float>(viewHeight());
    fitZoom_ = std::min(w / std::max(worldSize_.x, 1.0f), h / std::max(worldSize_.y, 1.0f));
    camera_ = Camera2D{Vector2{w / 2, h / 2}, Vector2{worldSize_.x / 2, worldSize_.y / 2}, 0.0f, fitZoom_};
}

// Scale the road map's meters so the whole map fits the start-size map area (with a margin) at
// zoom 1. The scale stays fixed; a different window size only changes the camera (fitView).
void Renderer::useRoadMap(const Graph& g) {
    road_ = true;
    roadScale_ = 1.0f;
    roadMin_ = Vector2{0, 0};
    worldSize_ = Vector2{static_cast<float>(kStartMapW), static_cast<float>(kStartH)};
    if (g.nodeCount() == 0) { fitView(); return; }
    Vector2 lo{g.node(0).x, g.node(0).y}, hi = lo;
    for (NodeId id = 1; id < g.nodeCount(); ++id) {
        lo.x = std::min(lo.x, g.node(id).x); lo.y = std::min(lo.y, g.node(id).y);
        hi.x = std::max(hi.x, g.node(id).x); hi.y = std::max(hi.y, g.node(id).y);
    }
    roadMin_ = lo;
    const float w = std::max(hi.x - lo.x, 1.0f), h = std::max(hi.y - lo.y, 1.0f);
    roadScale_ = std::min((kStartMapW - 2 * kRoadMargin) / w, (kStartH - 2 * kRoadMargin) / h);
    worldSize_ = Vector2{w * roadScale_ + 2 * kRoadMargin, h * roadScale_ + 2 * kRoadMargin};
    fitView();
}

Vector2 Renderer::pointOf(const Graph& g, NodeId id) const {
    const Node& n = g.node(id);
    if (road_) return Vector2{(n.x - roadMin_.x) * roadScale_ + kRoadMargin, (n.y - roadMin_.y) * roadScale_ + kRoadMargin};
    return Vector2{(n.x + 0.5f) * cellSize_, (n.y + 0.5f) * cellSize_};   // grid nodes sit at x, y = their cell
}

Vector2 Renderer::worldToRoad(Vector2 world) const {
    return Vector2{(world.x - kRoadMargin) / roadScale_ + roadMin_.x, (world.y - kRoadMargin) / roadScale_ + roadMin_.y};
}

// Grid sizes scale with the cells; road map sizes stay the same number of screen pixels at any zoom
float Renderer::width(float gridCells, float roadPixels) const {
    return road_ ? roadPixels / camera_.zoom : gridCells * cellSize_;
}

// Footpaths first, thin and dim, then roads on top, so the street layout reads at a glance
void Renderer::drawGraph(const RoadMap& m) {
    const Graph& g = m.graph;
    for (bool foot : {true, false}) {
        const float thickness = width(0, foot ? 1.0f : 2.0f);
        const Color color = foot ? kFootpath : kRoad;
        for (NodeId id = 0; id < g.nodeCount(); ++id)
            for (const Edge& e : g.neighbors(id))
                if (m.footpaths.count({id, e.to}) == static_cast<std::size_t>(foot))
                    DrawLineEx(pointOf(g, id), pointOf(g, e.to), thickness, color);
    }
    const float thick = width(0, 4.0f);
    for (const auto& [from, e] : g.blockedEdges()) DrawLineEx(pointOf(g, from), pointOf(g, e.to), thick, kBlockedRoad);
}

void Renderer::drawCredit() {
    // OpenStreetMap's license asks for this credit wherever the map is shown
    const float size = 14.0f * uiScale();
    const std::vector<TextLine> lines{{"\xC2\xA9 OpenStreetMap contributors", kCreditText}};   // the copyright sign in UTF-8
    drawTextBox(ImVec2(4.0f, static_cast<float>(mapHeight()) - 4.0f - boxHeight(size, 1, 0.4f * size, 0)), size, lines);
}

void Renderer::drawSearch(const Graph& g, const Pathfinder& pf) {
    // Grid: a translucent square per cell, so the terrain underneath still shows. Road map: a small dot
    // per node, and none for the path itself, since the outlined route line already shows it.
    const float size = road_ ? width(0, 3.0f) : cellSize_;
    for (NodeId id = 0; id < g.nodeCount(); ++id) {
        Color c;
        switch (pf.state(id)) {
            case NodeState::Frontier: c = kFrontier; break;
            case NodeState::Visited:  c = kVisited; break;
            case NodeState::Path:     c = kPathColor; break;
            default:                  continue;            // unvisited: no overlay
        }
        const Vector2 p = pointOf(g, id);
        if (road_) {
            if (pf.state(id) != NodeState::Path) DrawCircleV(p, size / 2, c);
            continue;
        }
        DrawRectangleV(Vector2{p.x - size / 2, p.y - size / 2}, Vector2{size, size}, c);
    }
}

void Renderer::drawMarkers(const Graph& g, NodeId start, NodeId goal) {
    auto mark = [&](NodeId id, Color c) {
        if (id < 0 || id >= g.nodeCount()) return;
        const Vector2 p = pointOf(g, id);
        if (road_) {
            DrawCircleV(p, width(0, 8.0f), kStopText);           // a dark ring, so it shows on any road
            DrawCircleV(p, width(0, 6.0f), c);
            return;
        }
        // Inset squares, so a thin edge of the terrain still shows around them
        const float size = cellSize_ * 0.7f;
        DrawRectangleV(Vector2{p.x - size / 2, p.y - size / 2}, Vector2{size, size}, c);
    };
    mark(start, kStart);
    mark(goal, kGoal);
}

void Renderer::drawStops(const Graph& g, const std::vector<NodeId>& stops) {
    // A white circle per stop with its number (1, 2, ...)
    const float radius = width(0.45f, 9.0f);
    for (std::size_t i = 0; i < stops.size(); ++i) {
        if (stops[i] < 0 || stops[i] >= g.nodeCount()) continue;
        const Vector2 centre = pointOf(g, stops[i]);
        const std::string label = std::to_string(i + 1);
        if (road_) {
            // Road maps are drawn at well under one pixel per world unit, so DrawText's whole-number
            // size and position would round the digits bigger than the circle and off its centre.
            // DrawTextEx takes fractions, so the number stays centred and the same size on screen.
            DrawCircleV(centre, width(0, 10.5f), kStopText);     // a dark ring, so it shows on any road
            DrawCircleV(centre, radius, kStop);
            const float size = width(0, 12.0f), spacing = size / 10;   // DrawText's spacing for the default font
            const Vector2 text = MeasureTextEx(GetFontDefault(), label.c_str(), size, spacing);
            DrawTextEx(GetFontDefault(), label.c_str(), Vector2{centre.x - text.x / 2, centre.y - text.y / 2}, size,
                       spacing, kStopText);
            continue;
        }
        DrawCircleV(centre, radius, kStop);
        const int fontSize = std::max(1, static_cast<int>(cellSize_ * 0.7f));
        const int w = MeasureText(label.c_str(), fontSize);
        DrawText(label.c_str(), static_cast<int>(centre.x) - w / 2, static_cast<int>(centre.y) - fontSize / 2,
                 fontSize, kStopText);
    }
}

// A thick line through a path's nodes, over a slightly wider dark outline so it stands out from
// roads, search squares and other legs. The whole outline goes down first: outlining one segment at
// a time would draw each outline over the colored line where it meets the segment before.
void Renderer::drawLine(const Graph& g, const Path& p, float thickness, Color c, bool outline) const {
    const float outer = thickness + width(0.1f, 2.0f);
    for (const auto& [size, color] : {std::pair{outer, kLineOutline}, std::pair{thickness, c}}) {
        if (!outline && size == outer) continue;
        if (!p.empty()) DrawCircleV(pointOf(g, p.front()), size / 2, color);
        for (std::size_t i = 1; i < p.size(); ++i) {
            DrawLineEx(pointOf(g, p[i - 1]), pointOf(g, p[i]), size, color);
            DrawCircleV(pointOf(g, p[i]), size / 2, color);   // rounds the corners
        }
    }
}

void Renderer::drawPath(const Graph& g, const Path& p) {
    drawLine(g, p, width(0.2f, 3.0f), kRouteLine);
}

void Renderer::drawResult(const Graph& g, const ProblemResult& r, int highlight) {
    for (const auto& [a, b] : r.treeEdges)                // MST: a thin line per tree edge
        DrawLineEx(pointOf(g, a), pointOf(g, b), width(0.15f, 2.0f), kTreeEdge);
    // Nested widths: the first leg is the widest and each later one narrower, drawn on top, so where
    // legs share a road every one of them still shows as a stripe. The widest is 3x the last.
    const std::size_t colors = sizeof(kLegColors) / sizeof(kLegColors[0]);
    const std::size_t n = r.legs.size();
    const float base = width(0.25f, 4.0f);
    if (highlight >= 0 && static_cast<std::size_t>(highlight) < n) {
        // One leg picked in the panel: the others faded, thin and unoutlined, the picked one bold on top
        for (std::size_t i = 0; i < n; ++i) {
            Color faded = kLegColors[i % colors];
            faded.a = 70;
            drawLine(g, r.legs[i], base, faded, false);
        }
        drawLine(g, r.legs[highlight], base * 2, kLegColors[highlight % colors]);
        return;
    }
    for (std::size_t i = 0; i < n; ++i) {
        const float scale = n > 1 ? 1.0f + 2.0f * static_cast<float>(n - 1 - i) / static_cast<float>(n - 1) : 1.0f;
        drawLine(g, r.legs[i], base * scale, kLegColors[i % colors]);
    }
}

// W4: every tile uses the camera as if it were tile 0, so a position in another tile is moved back
// to tile 0 first. That's the only place the tiles touch clicks.
int Renderer::viewWidth() const { return std::max(1, mapWidth() / cols_); }
int Renderer::viewHeight() const { return std::max(1, mapHeight() / rows_); }

Vector2 Renderer::tileCorner(int tile) const {
    return Vector2{static_cast<float>((tile % cols_) * viewWidth()), static_cast<float>((tile / cols_) * viewHeight())};
}

Vector2 Renderer::localMouse(Vector2 mouse) const {
    const int col = std::clamp(static_cast<int>(mouse.x) / viewWidth(), 0, cols_ - 1);
    const int row = std::clamp(static_cast<int>(mouse.y) / viewHeight(), 0, rows_ - 1);
    mouse.x -= static_cast<float>(col * viewWidth());
    mouse.y -= static_cast<float>(row * viewHeight());
    return mouse;
}

void Renderer::setTiles(int count) {
    // Up to 3 in one row; beyond that a near-square grid: 4 -> 2 x 2, 5-6 -> 3 x 2, 7-9 -> 3 x 3,
    // 10-12 -> 4 x 3, and so on. A last row that isn't full leaves the rest of it empty.
    count = std::max(count, 1);
    const int cols = count <= 3 ? count : static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count))));
    const int rows = (count + cols - 1) / cols;
    if (cols == cols_ && rows == rows_) return;
    cols_ = cols;
    rows_ = rows;
    fitView();
}

void Renderer::drawDividers() {
    for (int c = 1; c < cols_; ++c) DrawRectangle(c * viewWidth() - 1, 0, 2, mapHeight(), kRaceDivider);
    for (int r = 1; r < rows_; ++r) DrawRectangle(0, r * viewHeight() - 1, mapWidth(), 2, kRaceDivider);
}

void Renderer::drawRaceLabel(int tile, const std::string& title, const std::string& detail,
                             const std::string& badge, Color badgeColor) {
    // Smaller as more tiles share a row, so the label fits a narrow tile
    const float size = (cols_ <= 2 ? 17.0f : cols_ == 3 ? 15.0f : 13.0f) * uiScale();
    std::vector<TextLine> lines{{title, kCreditText}, {detail, kCreditText}};
    if (!badge.empty()) lines.push_back({badge, badgeColor});
    const Vector2 corner = tileCorner(tile);
    drawTextBox(ImVec2(corner.x + 8, corner.y + 8), size, lines);
}

Vector2 Renderer::screenToWorld(Vector2 mouse) const { return GetScreenToWorld2D(localMouse(mouse), camera_); }

void Renderer::updateCamera() {
    // Zoom with the wheel, toward the cursor: the world point under the cursor stays put
    const float wheel = GetMouseWheelMove();
    if (wheel != 0.0f) {
        const Vector2 mouse = localMouse(GetMousePosition());   // W4: the same spot in any tile
        camera_.target = GetScreenToWorld2D(mouse, camera_);
        camera_.offset = mouse;
        camera_.zoom = std::clamp(camera_.zoom * (1.0f + 0.1f * wheel), fitZoom_ * kMinZoom,
                                  fitZoom_ * (road_ ? kMaxRoadZoom : kMaxZoom));   // relative to the fitted view
    }

    // Pan by dragging with the right or middle mouse button
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) {
        const Vector2 delta = GetMouseDelta();
        camera_.target = Vector2Subtract(camera_.target, Vector2Scale(delta, 1.0f / camera_.zoom));
    }
}

void Renderer::beginWorld(int tile) {
    const Vector2 corner = tileCorner(tile);
    // never draw under the panel (or in another tile)
    BeginScissorMode(static_cast<int>(corner.x), static_cast<int>(corner.y), viewWidth(), viewHeight());
    Camera2D camera = camera_;
    camera.offset.x += corner.x;                               // another tile: same view, moved over
    camera.offset.y += corner.y;
    BeginMode2D(camera);
}

void Renderer::endWorld() {
    EndMode2D();
    EndScissorMode();
}

}
