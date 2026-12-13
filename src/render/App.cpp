#include "App.h"

#include "Colors.h"
#include "Layout.h"
#include "core/Algorithm.h"
#include "problems/Tour.h"
#include "imgui.h"
#include "raylib.h"
#include "rlImGui.h"

#include <algorithm>
#include <cmath>

namespace pf {

namespace {
// "Shortest path" (the animated search), then every problem mode in B's factory
const std::vector<std::string>& modeNames() {
    static const std::vector<std::string> names = [] {
        std::vector<std::string> all{"Shortest path"};
        for (const std::string& n : problemFactory().names()) all.push_back(n);
        return all;
    }();
    return names;
}

bool isTour(const std::string& mode) { return mode.rfind("Tour", 0) == 0; }   // "Tour (exact)", "Tour (nearest neighbor)"

// 60 x 45 cells at 16 px fill the 960 x 720 map area exactly
constexpr int kMapCols = 60;
constexpr int kMapRows = 45;

// The single place a pathfinder is created. If the name doesn't exist, fall back to the
// first algorithm in the factory instead of crashing. Every new pathfinder gets the weight
// right away (only A* uses it), so it can never be forgotten.
std::unique_ptr<Pathfinder> makePathfinder(const std::string& name, float weight) {
    std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
    if (!pf) pf = PathfinderFactory::create(PathfinderFactory::names().front());
    pf->setWeight(weight);
    return pf;
}
}  // namespace

void App::run() {
    InitWindow(kWindowW, kWindowH, "Pathfinding Visualizer");
    SetTargetFPS(60);
    rlImGuiSetup(true);                            // true = ImGui's dark theme

    ui_.setBrushSection([this] { editor_.drawBrushControls(brush_); });
    generators_.push_back(std::make_unique<RandomWallGenerator>());
    generators_.push_back(std::make_unique<CaveGenerator>());
    generators_.push_back(std::make_unique<MazeGenerator>());
    std::vector<std::string> mapTypes;
    for (const auto& g : generators_) mapTypes.push_back(g->name());
    ui_.setMapTypes(mapTypes);
    generator_ = generators_.front().get();
    newGridMap();
    restartSearch();

    while (!WindowShouldClose()) {
        handleInput();
        update();
        draw();
    }

    rlImGuiShutdown();
    CloseWindow();
}

void App::newGridMap() {
    for (const auto& g : generators_)
        if (g->name() == settings_.mapType) generator_ = g.get();
    map_ = generator_->generate(kMapCols, kMapRows, seed_++);
    // Start and goal go in the inside corners. If a corner is cut off from the largest open
    // area (common in caves), it moves to the nearest cell that is connected (D's helper).
    map_.set(1, 1, Terrain::Grass);
    map_.set(kMapCols - 2, kMapRows - 2, Terrain::Grass);
    graph_ = map_.toGraph();
    const auto [sx, sy] = mainAreaCellNear(map_, 1, 1);
    const auto [gx, gy] = mainAreaCellNear(map_, kMapCols - 2, kMapRows - 2);
    start_ = graph_.id(sx, sy);
    goal_ = graph_.id(gx, gy);
    stops_.clear();
}

void App::restartSearch() {
    clearResult();                                 // any restart also invalidates a problem's result
    pf_ = makePathfinder(settings_.algorithm, settings_.weight);
    appliedWeight_ = settings_.weight;
    pf_->start(graph_, start_, goal_);
    searchDone_ = false;
    stepBudget_ = 0.0f;
    settings_.algorithm = pf_->name();             // keep the panel in sync if the fallback was used
    ui_.setAlgorithm(pf_->name());
}

void App::finishSearch() {
    searchDone_ = true;
    pausePlayback();
}

void App::pausePlayback() {
    stepBudget_ = 0.0f;
    settings_.playing = false;
    ui_.setPlaying(false);
}

SearchStatus App::searchStatus() const {
    if (settings_.mode != "Shortest path") {      // problem modes: solved or not
        if (!result_) return SearchStatus::Ready;
        if (settings_.mode == "MST") return SearchStatus::Found;   // never fails; its result has no legs
        return result_->legs.empty() ? SearchStatus::NoRoute : SearchStatus::Found;
    }
    if (!pf_) return SearchStatus::Ready;
    if (searchDone_) return pf_->path().empty() ? SearchStatus::NoRoute : SearchStatus::Found;
    if (settings_.playing) return SearchStatus::Running;
    return pf_->stats().nodesExpanded > 0 ? SearchStatus::Paused : SearchStatus::Ready;
}

void App::clearResult() {
    problem_.reset();
    result_.reset();
    message_.clear();
}

void App::solveProblem() {
    clearResult();
    // The exact tour tries every order, so it has a limit (the start counts as a stop)
    if (settings_.mode == "Tour (exact)" && 1 + static_cast<int>(stops_.size()) > TourProblem::kMaxExactStops) {
        message_ = "Exact tour: at most " + std::to_string(TourProblem::kMaxExactStops - 1) +
                   " stops plus the start. Try nearest neighbor.";
        return;
    }
    problem_ = problemFactory().create(settings_.mode);
    if (!problem_) return;
    // Each problem gets its own pathfinder, separate from the animated one (MST ignores it)
    problem_->setPathfinder(makePathfinder(settings_.algorithm, settings_.weight));
    // Waypoints: start -> stops in click order -> goal. Tours: start and the stops, then back to
    // the start, so no goal. MST: the whole map, no stops.
    std::vector<NodeId> visit;
    if (settings_.mode != "MST") {
        visit.push_back(start_);
        visit.insert(visit.end(), stops_.begin(), stops_.end());
        if (!isTour(settings_.mode)) visit.push_back(goal_);
    }
    problem_->setStops(visit);
    result_ = problem_->solve(graph_);
}

RunStats App::shownStats() const {
    if (settings_.mode == "Shortest path") return pf_ ? pf_->stats() : RunStats{};
    RunStats s;
    s.nodesExpanded = -1;                          // problems don't report it: the panel shows "-"
    if (!result_) return s;
    s.pathCost = result_->totalCost;
    for (const Path& leg : result_->legs) s.pathLength += static_cast<int>(leg.size()) - 1;
    if (settings_.mode == "MST") s.pathLength = static_cast<int>(result_->treeEdges.size());   // shown as "Tree edges"
    s.micros = result_->micros;
    return s;
}

void App::handleInput() {
    // The camera only reacts when the mouse is over the map, not over the panel
    const bool overPanel = ImGui::GetIO().WantCaptureMouse || GetMouseX() >= kMapW;
    if (overPanel) { lastPaint_.reset(); return; }   // a drag that leaves the map ends there
    renderer_.updateCamera();

    const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    if (settings_.tool == MouseTool::Paint && !shift) {
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) { lastPaint_.reset(); return; }
        if (const auto cell = cellUnderMouse()) paintStroke(*cell);
        return;
    }

    if (!IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) return;
    const std::optional<NodeId> cell = openCellUnderMouse();
    if (!cell) return;                             // off the map, or a wall
    if (shift) {
        stops_.push_back(*cell);                   // shift-click: add a stop, whatever the tool
        clearResult();                             // the route no longer matches the stops
        return;
    }
    if (settings_.tool == MouseTool::Start) start_ = *cell;
    else goal_ = *cell;
    restartSearch();                               // a new start or goal: begin again, paused
    pausePlayback();
}

std::optional<std::pair<int, int>> App::cellUnderMouse() const {
    const Vector2 world = renderer_.screenToWorld(GetMousePosition());
    const int x = static_cast<int>(std::floor(world.x / renderer_.cellSize()));
    const int y = static_cast<int>(std::floor(world.y / renderer_.cellSize()));
    if (x < 0 || x >= map_.width() || y < 0 || y >= map_.height()) return std::nullopt;
    return std::pair<int, int>{x, y};
}

std::optional<NodeId> App::openCellUnderMouse() const {
    const auto cell = cellUnderMouse();
    if (!cell || map_.at(cell->first, cell->second) == Terrain::Wall) return std::nullopt;
    return graph_.id(cell->first, cell->second);
}

void App::paintStroke(std::pair<int, int> to) {
    const std::pair<int, int> from = lastPaint_.value_or(to);
    if (lastPaint_ && from == to) return;          // still on the same cell: nothing new to paint
    lastPaint_ = to;

    pf_.reset();                                   // drop the searches BEFORE their graph changes
    clearResult();

    // The start and goal stay open: remember them, and undo a wall painted over them
    auto [sx, sy] = graph_.cell(start_);
    auto [gx, gy] = graph_.cell(goal_);
    const Terrain startWas = map_.at(sx, sy), goalWas = map_.at(gx, gy);

    // Paint every cell on the line from the last drag position, so fast drags leave no gaps
    // (Bresenham's line: steps one cell at a time toward `to`)
    int x = from.first, y = from.second;
    const int dx = std::abs(to.first - x), dy = -std::abs(to.second - y);
    const int stepX = x < to.first ? 1 : -1, stepY = y < to.second ? 1 : -1;
    int error = dx + dy;
    while (true) {
        brush_.paint(map_, x, y);
        if (x == to.first && y == to.second) break;
        const int twice = 2 * error;
        if (twice >= dy) { error += dy; x += stepX; }
        if (twice <= dx) { error += dx; y += stepY; }
    }

    if (map_.at(sx, sy) == Terrain::Wall) map_.set(sx, sy, startWas);
    if (map_.at(gx, gy) == Terrain::Wall) map_.set(gx, gy, goalWas);

    graph_ = map_.toGraph();
    restartSearch();
    pausePlayback();
}

void App::update() {
    // A new map, Reset, or a different algorithm restarts the search, paused at the start.
    if (settings_.newMap) {
        pf_.reset();                               // drop the old searches before their graph is replaced
        clearResult();
        newGridMap();
        restartSearch();
        pausePlayback();
        return;
    }
    if (settings_.clearStops) { stops_.clear(); clearResult(); }
    if (settings_.mode != shownMode_) {          // switching modes starts over, paused
        shownMode_ = settings_.mode;
        restartSearch();
        pausePlayback();
        return;
    }
    if (settings_.reset || settings_.algorithm != pf_->name() || settings_.weight != appliedWeight_) {
        restartSearch();
        pausePlayback();
        return;
    }

    if (settings_.mode != "Shortest path") {       // problem modes don't step: Solve runs them at once
        if (settings_.solve) solveProblem();
        return;
    }

    if (settings_.playing) {
        if (searchDone_) restartSearch();          // Play on a finished search runs it again
        // Owe speed x frame-time steps; cap the debt so one slow frame can't run a huge burst
        stepBudget_ = std::min(stepBudget_ + GetFrameTime() * settings_.speed, settings_.speed * 0.25f + 1.0f);
        while (stepBudget_ >= 1.0f) {
            stepBudget_ -= 1.0f;
            if (!pf_->step()) { finishSearch(); break; }
        }
    } else if (settings_.stepOnce && !searchDone_) {
        if (!pf_->step()) finishSearch();          // exactly one node per click
    }
}

void App::draw() {
    BeginDrawing();
    ClearBackground(kMapBackground);

    renderer_.beginWorld();                        // map space, clipped to the map area
    renderer_.drawMap(map_);
    if (settings_.mode == "Shortest path") {
        if (pf_) renderer_.drawSearch(graph_, *pf_);
        if (pf_ && searchDone_) renderer_.drawPath(graph_, pf_->path());
    } else if (result_) {
        renderer_.drawResult(graph_, *result_);
    }
    // MST covers the whole map, so no markers. Tours return to the start, so no goal.
    const bool mst = settings_.mode == "MST", tour = isTour(settings_.mode);
    if (!mst) renderer_.drawMarkers(graph_, start_, tour ? -1 : goal_);
    if (mst) {
        // no stops
    } else if (tour && result_ && !result_->stopOrder.empty()) {
        // After solving, number the stops in the order the tour visits them (the start is first)
        renderer_.drawStops(graph_, std::vector<NodeId>(result_->stopOrder.begin() + 1, result_->stopOrder.end()));
    } else {
        renderer_.drawStops(graph_, stops_);
    }
    renderer_.endWorld();

    rlImGuiBegin();
    ui_.setStatus(searchStatus());
    ui_.setMessage(message_);
    settings_ = ui_.draw(shownStats(), PathfinderFactory::names(), modeNames());
    rlImGuiEnd();

    EndDrawing();
}

}
