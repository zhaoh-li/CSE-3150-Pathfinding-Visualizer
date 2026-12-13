#include "Renderer.h"

#include "Colors.h"
#include "Layout.h"
#include "raymath.h"
#include <algorithm>
#include <string>

namespace pf {

namespace {
constexpr float kMinZoom = 0.25f;
constexpr float kMaxZoom = 4.0f;
constexpr float kGridLineZoom = 2.0f;        // grid lines only once zoomed in this far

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

void Renderer::drawSearch(const Graph& g, const Pathfinder& pf) {
    // Translucent overlay per node, so the terrain underneath still shows
    for (NodeId id = 0; id < g.nodeCount(); ++id) {
        Color c;
        switch (pf.state(id)) {
            case NodeState::Frontier: c = kFrontier; break;
            case NodeState::Visited:  c = kVisited; break;
            case NodeState::Path:     c = kPathColor; break;
            default:                  continue;            // unvisited: no overlay
        }
        const Node& n = g.node(id);                        // grid nodes sit at x, y = their cell
        DrawRectangleV(Vector2{n.x * cellSize_, n.y * cellSize_}, Vector2{cellSize_, cellSize_}, c);
    }
}

void Renderer::drawMarkers(const GridGraph& g, NodeId start, NodeId goal) {
    // Inset squares, so a thin edge of the terrain still shows around them
    const float inset = cellSize_ * 0.15f;
    const float size = cellSize_ - 2 * inset;
    auto mark = [&](NodeId id, Color c) {
        if (id < 0 || id >= g.nodeCount()) return;
        auto [x, y] = g.cell(id);
        DrawRectangleV(Vector2{x * cellSize_ + inset, y * cellSize_ + inset}, Vector2{size, size}, c);
    };
    mark(start, kStart);
    mark(goal, kGoal);
}

void Renderer::drawStops(const GridGraph& g, const std::vector<NodeId>& stops) {
    // A white circle per stop with its number (1, 2, ...) in visiting order
    const float radius = cellSize_ * 0.45f;
    const int fontSize = static_cast<int>(cellSize_ * 0.7f);
    for (std::size_t i = 0; i < stops.size(); ++i) {
        if (stops[i] < 0 || stops[i] >= g.nodeCount()) continue;
        auto [x, y] = g.cell(stops[i]);
        const Vector2 centre{(x + 0.5f) * cellSize_, (y + 0.5f) * cellSize_};
        DrawCircleV(centre, radius, kStop);
        const std::string label = std::to_string(i + 1);
        const int w = MeasureText(label.c_str(), fontSize);
        DrawText(label.c_str(), static_cast<int>(centre.x) - w / 2, static_cast<int>(centre.y) - fontSize / 2,
                 fontSize, kStopText);
    }
}

namespace {
// A thick line through the centres of a path's nodes (grid nodes sit at x, y = their cell)
void drawLine(const Graph& g, const Path& p, float cellSize, float thickness, Color c) {
    auto centre = [&](NodeId id) {
        const Node& n = g.node(id);
        return Vector2{(n.x + 0.5f) * cellSize, (n.y + 0.5f) * cellSize};
    };
    for (std::size_t i = 1; i < p.size(); ++i) {
        DrawLineEx(centre(p[i - 1]), centre(p[i]), thickness, c);
        DrawCircleV(centre(p[i]), thickness / 2, c);     // rounds the corners
    }
}
}  // namespace

void Renderer::drawPath(const Graph& g, const Path& p) {
    drawLine(g, p, cellSize_, cellSize_ * 0.2f, kRouteLine);
}

void Renderer::drawResult(const Graph& g, const ProblemResult& r) {
    for (const auto& [a, b] : r.treeEdges)                // MST: a thin line per tree edge
        drawLine(g, Path{a, b}, cellSize_, cellSize_ * 0.15f, kTreeEdge);
    const std::size_t colors = sizeof(kLegColors) / sizeof(kLegColors[0]);
    for (std::size_t i = 0; i < r.legs.size(); ++i)
        drawLine(g, r.legs[i], cellSize_, cellSize_ * 0.3f, kLegColors[i % colors]);
}

Vector2 Renderer::screenToWorld(Vector2 mouse) const { return GetScreenToWorld2D(mouse, camera_); }

void Renderer::updateCamera() {
    // Zoom with the wheel, toward the cursor: the world point under the cursor stays put
    const float wheel = GetMouseWheelMove();
    if (wheel != 0.0f) {
        const Vector2 mouse = GetMousePosition();
        camera_.target = GetScreenToWorld2D(mouse, camera_);
        camera_.offset = mouse;
        camera_.zoom = std::clamp(camera_.zoom * (1.0f + 0.1f * wheel), kMinZoom, kMaxZoom);
    }

    // Pan by dragging with the right or middle mouse button
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) {
        const Vector2 delta = GetMouseDelta();
        camera_.target = Vector2Subtract(camera_.target, Vector2Scale(delta, 1.0f / camera_.zoom));
    }
}

void Renderer::beginWorld() {
    BeginScissorMode(0, 0, kMapW, kWindowH);       // never draw under the panel
    BeginMode2D(camera_);
}

void Renderer::endWorld() {
    EndMode2D();
    EndScissorMode();
}

}
