#include "App.h"

#include "Colors.h"
#include "Layout.h"
#include "core/Algorithm.h"
#include "geo/OsmLoader.h"
#include "geo/Places.h"
#include "imgui.h"
#include "raylib.h"
#include "rlImGui.h"

#include <algorithm>
#include <cmath>

namespace pf {

namespace {
// "Shortest path" (the animated search), "Race" (several of them side by side, W4), then every
// problem mode in B's factory
const std::vector<std::string>& modeNames() {
    static const std::vector<std::string> names = [] {
        std::vector<std::string> all{"Shortest path", "Race"};
        for (const std::string& n : problemFactory().names()) all.push_back(n);
        return all;
    }();
    return names;
}

// The cost of walking a path: the cheapest edge between each pair of nodes, as the search used
Cost pathCost(const Graph& g, const Path& p) {
    Cost total = 0;
    for (std::size_t i = 1; i < p.size(); ++i) {
        Cost best = -1;
        for (const Edge& e : g.neighbors(p[i - 1]))
            if (e.to == p[i] && (best < 0 || e.weight < best)) best = e.weight;
        if (best > 0) total += best;
    }
    return total;
}

bool isTour(const std::string& mode) { return mode.rfind("Tour", 0) == 0; }   // "Tour (exact)", "Tour (nearest neighbor)"

// 60 x 45 cells at 16 px fill the 960 x 720 map area exactly
constexpr int kMapCols = 60;
constexpr int kMapRows = 45;

// E's campus roads. The path is relative, so the app runs from the pathfinder folder.
constexpr const char* kRoadFile = "data/uconn_storrs_roads.json";

// The single place a pathfinder is created. If the name doesn't exist, fall back to the
// first algorithm in the factory instead of crashing. Every new pathfinder gets the weight and
// the heuristic scale right away (only A* and Greedy use them), so they can never be forgotten.
std::unique_ptr<Pathfinder> makePathfinder(const std::string& name, float weight, float scale) {
    std::unique_ptr<Pathfinder> pf = PathfinderFactory::create(name);
    if (!pf) pf = PathfinderFactory::create(PathfinderFactory::names().front());
    pf->setWeight(weight);
    pf->setHeuristicScale(scale);
    return pf;
}
}  // namespace

void App::run() {
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);         // must come before InitWindow
    InitWindow(kStartW, kStartH, "Pathfinding Visualizer");
    SetWindowMinSize(kMinW, kMinH);
    SetTargetFPS(60);
    // ImGui's scalable font instead of its 13 px pixel font, so the panel text stays sharp when scaled
    rlImGuiSetLoadFontsCallback([] {
        ImFontConfig font;
        font.SizePixels = 13.0f;
        ImGui::GetIO().Fonts->AddFontDefaultVector(&font);
    });
    rlImGuiSetup(true);                            // true = ImGui's dark theme
    UI::setupStyle();

    ui_.setBrushSection([this] {
        editor_.drawBrushControls(brush_);
        if (editor_.drawUndoButtons(history_, map_)) undoClicked_ = true;   // W4: map_ changed
    });
    // D's tools draw inside the panel; when one changes something, update() reacts next frame
    ui_.setGridTools([this] { if (editor_.drawFileButtons(map_)) gridMapLoaded_ = true; });
    ui_.setRoadTools([this] {
        if (roadMap_ && editor_.drawPlacePicker(*roadMap_, start_, goal_)) markersMoved_ = true;
    });
    ui_.setRouteStats([this] {
        if (roadMap_ && !racing())                 // the race table already shows both routes
            editor_.drawRouteStats(*roadMap_, shownRoute(), source_ == MapSource::RoadWalk ? TravelMode::Walk : TravelMode::Drive);
    });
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
    history_.clear();                              // W4: the old edits belong to the old map
    strokeBefore_.reset();
    // Start and goal go in the inside corners. If a corner is cut off from the largest open
    // area (common in caves), it moves to the nearest cell that is connected (D's helper).
    map_.set(1, 1, Terrain::Grass);
    map_.set(kMapCols - 2, kMapRows - 2, Terrain::Grass);
    graph_ = map_.toGraph();
    renderer_.useGrid(map_);                       // same size as before: the view stays as it was
    placeGridMarkers();
}

// Start and goal in the grid's inside corners (moved into the largest open area if sealed off),
// and no stops. Uses the map's own size, since a loaded map can be any size.
void App::placeGridMarkers() {
    // The corners are kept inside the map, so even a tiny loaded map (say 1 x 1) works
    const int right = std::max(0, std::min(map_.width() - 2, map_.width() - 1));
    const int bottom = std::max(0, std::min(map_.height() - 2, map_.height() - 1));
    const int left = std::min(1, map_.width() - 1), top = std::min(1, map_.height() - 1);
    const auto [sx, sy] = mainAreaCellNear(map_, left, top);
    const auto [gx, gy] = mainAreaCellNear(map_, right, bottom);
    start_ = graph_.id(sx, sy);
    goal_ = graph_.id(gx, gy);
    stops_.clear();
}

const Graph& App::activeGraph() const {
    if (roadMap_) return roadMap_->graph;
    return graph_;
}

float App::heuristicScale() const { return roadMap_ ? roadMap_->heuristicScale : 1.0f; }

// Drop everything that points at the current graph. Call BEFORE the graph changes or goes away.
void App::resetSearch() {
    pf_.reset();
    race_.clear();                                 // W4: the racers point at the graph too
    clearResult();
}

bool App::racing() const { return settings_.mode == "Race"; }

// One step of whatever is animating. Racing: one node for each racer still going.
bool App::stepSearch() {
    if (!racing()) return pf_->step();
    race_.step();
    return !race_.finished();
}

// Switch between the grid and the campus road map. Start, goal and stops go back to defaults, so
// no old node ID survives the switch. If the road map can't be loaded, stay on the grid.
void App::setSource(MapSource s) {
    resetSearch();
    std::string error;
    if (s == MapSource::Grid) {
        roadMap_.reset();
        renderer_.useGrid(map_);
        placeGridMarkers();
    } else if (!loadRoadMap(kRoadFile, s == MapSource::RoadWalk ? TravelMode::Walk : TravelMode::Drive)) {
        error = std::string("Couldn't load ") + kRoadFile + ". Run the app from the pathfinder folder.";
        s = MapSource::Grid;
        roadMap_.reset();
        renderer_.useGrid(map_);
        placeGridMarkers();
    }
    source_ = s;
    settings_.source = s;
    ui_.setSource(s);
    restartSearch();
    pausePlayback();
    message_ = error;                              // after the restart, which clears old messages
}

// Load E's road map in a travel mode. Start and goal default to two campus places, so a route
// shows right away. Returns false (and changes nothing) if the file can't be loaded.
bool App::loadRoadMap(const std::string& path, TravelMode mode) {
    resetSearch();                                 // before the old road graph goes away
    std::optional<RoadMap> loaded = OsmLoader::load(path, mode);
    if (!loaded) return false;
    roadMap_ = std::move(loaded);
    renderer_.useRoadMap(roadMap_->graph);
    const auto place = [&](const char* name, NodeId fallback) {
        const auto it = roadMap_->places.find(name);
        return it != roadMap_->places.end() ? it->second : fallback;
    };
    start_ = place("Library", 0);
    goal_ = place("Dorm (South Campus)", roadMap_->graph.nodeCount() - 1);
    stops_.clear();
    return true;
}

void App::restartSearch() {
    clearResult();                                 // any restart also invalidates a problem's result
    pf_ = makePathfinder(settings_.algorithm, settings_.weight, heuristicScale());
    appliedWeight_ = settings_.weight;
    pf_->start(activeGraph(), start_, goal_);
    searchDone_ = false;
    stepBudget_ = 0.0f;
    settings_.algorithm = pf_->name();             // keep the panel in sync if the fallback was used
    ui_.setAlgorithm(pf_->name());
    if (!racing()) { race_.clear(); renderer_.setTiles(1); return; }
    // W4: each ticked algorithm gets its own pathfinder, made the same way, so weight and scale are set
    std::vector<std::unique_ptr<Pathfinder>> racers;
    for (const std::string& name : settings_.racers)
        racers.push_back(makePathfinder(name, settings_.weight, heuristicScale()));
    race_.start(activeGraph(), std::move(racers), start_, goal_);
    settings_.racers = race_.names();              // keep the panel in sync if a fallback was used
    ui_.setRacers(settings_.racers);
    renderer_.setTiles(race_.size());              // one tile per racer; refits only if the count changed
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
    if (racing()) {                                // W4: all racers together
        if (!race_.running()) return SearchStatus::Ready;
        if (searchDone_) return race_.runner(0).path().empty() ? SearchStatus::NoRoute : SearchStatus::Found;
        if (settings_.playing) return SearchStatus::Running;
        return race_.stepsTaken(0) > 0 ? SearchStatus::Paused : SearchStatus::Ready;
    }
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
    ui_.clearLegSelection();                       // a highlighted leg belongs to the old result
}

// The Legs list: "1: Start -> 1  (34)". Positions in stopOrder match the numbers on the map: the
// start is first, waypoints end at the goal, and a tour's last leg returns to the start.
std::vector<std::string> App::legLabels() const {
    std::vector<std::string> labels;
    if (!result_ || settings_.mode == "MST") return labels;
    const std::vector<NodeId>& order = result_->stopOrder;
    const bool tour = isTour(settings_.mode);
    auto name = [&](std::size_t k) -> std::string {
        if (k == 0 || k == order.size()) return "Start";              // k == size: a tour back home
        if (!tour && k + 1 == order.size()) return "Goal";
        return std::to_string(k);
    };
    const char* unit = source_ == MapSource::Grid ? "" : " s";
    for (std::size_t i = 0; i < result_->legs.size(); ++i) {
        std::string label = std::to_string(i + 1) + ": ";
        label += i + 1 <= order.size() ? name(i) + " -> " + name(i + 1) : "Leg";
        label += "  (" + std::to_string(static_cast<long>(std::lround(pathCost(activeGraph(), result_->legs[i])))) + unit + ")";
        labels.push_back(label);
    }
    return labels;
}

void App::solveProblem() {
    clearResult();
    problem_ = problemFactory().create(settings_.mode);
    if (!problem_) return;
    // Each problem gets its own pathfinder, separate from the animated one (MST ignores it)
    problem_->setPathfinder(makePathfinder(settings_.algorithm, settings_.weight, heuristicScale()));
    // Waypoints: start -> stops in click order -> goal. Tours: start and the stops, then back to
    // the start, so no goal. MST: the whole map, no stops.
    std::vector<NodeId> visit;
    if (settings_.mode != "MST") {
        visit.push_back(start_);
        visit.insert(visit.end(), stops_.begin(), stops_.end());
        if (!isTour(settings_.mode)) visit.push_back(goal_);
    }
    // W4: some modes have a stop limit (B's maxStops(), the start included). Above it, say so and
    // name the modes that could take this many, instead of solving to an empty result.
    const int limit = problem_->maxStops();
    if (limit >= 0 && static_cast<int>(visit.size()) > limit) {
        std::string others;
        for (const std::string& name : problemFactory().names()) {
            if (name == settings_.mode || !isTour(name) || !isTour(settings_.mode)) continue;
            const int theirs = problemFactory().create(name)->maxStops();
            if (theirs < 0 || theirs >= static_cast<int>(visit.size())) others += (others.empty() ? "" : " or ") + name;
        }
        message_ = settings_.mode + ": at most " + std::to_string(limit - 1) + " stops plus the start." +
                   (others.empty() ? "" : " Try " + others + ".");
        problem_.reset();
        return;
    }
    problem_->setStops(visit);
    result_ = problem_->solve(activeGraph());
}

// The route the panel describes: a finished shortest path, or a problem's legs joined into one
Path App::shownRoute() const {
    if (settings_.mode == "Shortest path") return pf_ && searchDone_ ? pf_->path() : Path{};
    Path route;
    if (!result_) return route;
    for (const Path& leg : result_->legs)
        for (std::size_t i = 0; i < leg.size(); ++i)
            if (route.empty() || i > 0) route.push_back(leg[i]);   // each leg starts where the last ended
    return route;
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
    const bool overPanel = ImGui::GetIO().WantCaptureMouse || GetMouseX() >= mapWidth();
    if (overPanel) { endStroke(); return; }        // a drag that leaves the map ends there
    renderer_.updateCamera();

    const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    if (settings_.tool == MouseTool::Paint && !shift && !roadMap_) {
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) { endStroke(); return; }
        if (const auto cell = cellUnderMouse()) paintStroke(*cell);
        return;
    }

    if (!IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) return;
    if (roadMap_ && settings_.tool == MouseTool::BlockRoad && !shift) {
        // Blocking changes the graph, so drop the search first (even if no road is near the
        // click, since only D's function knows), then start again, paused
        resetSearch();
        editor_.handleRoadClick(*roadMap_, renderer_.worldToRoad(renderer_.screenToWorld(GetMousePosition())));
        restartSearch();
        pausePlayback();
        return;
    }
    const std::optional<NodeId> cell = nodeUnderMouse();
    if (!cell) return;                             // off the grid, or a wall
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

// Grid: the open cell under the mouse. Road map: the nearest road point to the mouse (E's nearestNode).
std::optional<NodeId> App::nodeUnderMouse() const {
    if (roadMap_) {
        const Vector2 meters = renderer_.worldToRoad(renderer_.screenToWorld(GetMousePosition()));
        return Places().nearestNode(*roadMap_, meters.x, meters.y);
    }
    const auto cell = cellUnderMouse();
    if (!cell || map_.at(cell->first, cell->second) == Terrain::Wall) return std::nullopt;
    return graph_.id(cell->first, cell->second);
}

void App::paintStroke(std::pair<int, int> to) {
    if (!lastPaint_ && !strokeBefore_) strokeBefore_ = map_;   // W4: a new drag; remember the map for undo
    const std::pair<int, int> from = lastPaint_.value_or(to);
    if (lastPaint_ && from == to) return;          // still on the same cell: nothing new to paint
    lastPaint_ = to;

    pf_.reset();                                   // drop the searches BEFORE their graph changes
    race_.clear();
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

// W4: one drag is one undo step. The map before the drag and the map now differ in exactly the
// cells it painted (including any start / goal cell it put back), and D's PaintCommand keeps those.
void App::endStroke() {
    lastPaint_.reset();
    if (!strokeBefore_) return;
    history_.push(PaintCommand::fromDiff(*strokeBefore_, map_));   // nothing is pushed if nothing changed
    strokeBefore_.reset();
}

// W4: an undo or redo changed map_. Handled like painting: the old search goes first, then the
// graph is rebuilt. Start or goal may now sit on a wall (if they were moved onto a cell that the
// undone stroke had opened), so they move to the nearest open cell, as on a loaded map.
void App::mapEdited() {
    resetSearch();
    graph_ = map_.toGraph();
    for (NodeId* marker : {&start_, &goal_}) {
        const auto [x, y] = graph_.cell(*marker);
        if (map_.at(x, y) != Terrain::Wall) continue;
        const auto [nx, ny] = mainAreaCellNear(map_, x, y);
        *marker = graph_.id(nx, ny);
    }
    restartSearch();
    pausePlayback();
}

void App::update() {
    // F11: borderless fullscreen on / off. Any change of window size refits the map. The size is
    // compared each frame rather than trusting a resize event, which some window systems send late.
    if (IsKeyPressed(KEY_F11) && !ImGui::GetIO().WantTextInput) ToggleBorderlessWindowed();
    if (GetScreenWidth() != windowW_ || GetScreenHeight() != windowH_) {
        windowW_ = GetScreenWidth();
        windowH_ = GetScreenHeight();
        renderer_.fitView();
        ui_.applyScale(uiScale());                 // bigger panel text on taller windows
    }
    // A new map, Reset, or a different algorithm restarts the search, paused at the start.
    if (settings_.source != source_) {             // grid / walking / driving
        setSource(settings_.source);
        return;
    }
    // W4: undo / redo, from D's buttons or the keyboard (grid map only; not while typing a file name)
    const bool ctrl = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    const bool shiftKey = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    if (!roadMap_ && ctrl && !ImGui::GetIO().WantTextInput) {
        endStroke();                               // a drag still going counts as finished first
        if (IsKeyPressed(KEY_Z) && !shiftKey && history_.undo(map_)) undoClicked_ = true;
        else if ((IsKeyPressed(KEY_Y) || (IsKeyPressed(KEY_Z) && shiftKey)) && history_.redo(map_)) undoClicked_ = true;
    }
    if (undoClicked_) {
        undoClicked_ = false;
        mapEdited();
        return;
    }
    if (gridMapLoaded_) {                          // D's Load button replaced map_
        gridMapLoaded_ = false;
        history_.clear();                          // W4: the old edits belong to the old map
        strokeBefore_.reset();
        resetSearch();                             // before graph_ is rebuilt
        graph_ = map_.toGraph();
        renderer_.useGrid(map_);                   // a loaded map of another size is refitted
        placeGridMarkers();                        // the loaded map can be any size
        restartSearch();
        pausePlayback();
        return;
    }
    if (markersMoved_) {                           // D's place picker moved start or goal
        markersMoved_ = false;
        restartSearch();
        pausePlayback();
        return;
    }
    if (settings_.newMap && !roadMap_) {
        resetSearch();                             // drop the old searches before their graph is replaced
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
    const bool racersChanged = racing() && race_.running() && settings_.racers != race_.names();   // W4
    if (settings_.reset || settings_.algorithm != pf_->name() || settings_.weight != appliedWeight_ || racersChanged) {
        restartSearch();
        pausePlayback();
        return;
    }

    if (settings_.mode != "Shortest path" && !racing()) {   // problem modes don't step: Solve runs them at once
        if (settings_.solve) solveProblem();
        return;
    }

    if (settings_.playing) {
        if (searchDone_) restartSearch();          // Play on a finished search runs it again
        // Owe speed x frame-time steps; cap the debt so one slow frame can't run a huge burst
        stepBudget_ = std::min(stepBudget_ + GetFrameTime() * settings_.speed, settings_.speed * 0.25f + 1.0f);
        while (stepBudget_ >= 1.0f) {
            stepBudget_ -= 1.0f;
            if (!stepSearch()) { finishSearch(); break; }
        }
    } else if (settings_.stepOnce && !searchDone_) {
        if (!stepSearch()) finishSearch();         // exactly one node per click (each racer, when racing)
    }
}

void App::draw() {
    BeginDrawing();
    ClearBackground(kMapBackground);

    const Graph& g = activeGraph();
    if (racing()) {
        drawRace(g);                               // W4: one tile per racer
    } else {
        renderer_.beginWorld();                    // map space, clipped to the map area
        if (roadMap_) renderer_.drawGraph(*roadMap_);
        else renderer_.drawMap(map_);
        if (settings_.mode == "Shortest path") {
            if (pf_) renderer_.drawSearch(g, *pf_);
            if (pf_ && searchDone_) renderer_.drawPath(g, pf_->path());
        } else if (result_) {
            renderer_.drawResult(g, *result_, settings_.highlightLeg);
        }
        // MST covers the whole map, so no markers. Tours return to the start, so no goal.
        const bool mst = settings_.mode == "MST", tour = isTour(settings_.mode);
        if (!mst) renderer_.drawMarkers(g, start_, tour ? -1 : goal_);
        if (mst) {
            // no stops
        } else if (tour && result_ && !result_->stopOrder.empty()) {
            // After solving, number the stops in the order the tour visits them (the start is first)
            renderer_.drawStops(g, std::vector<NodeId>(result_->stopOrder.begin() + 1, result_->stopOrder.end()));
        } else {
            renderer_.drawStops(g, stops_);
        }
        renderer_.endWorld();
    }

    rlImGuiBegin();
    // On-map text uses ImGui's font, so it's drawn inside the ImGui frame (under the panel)
    if (racing()) drawRaceLabels();                // W4
    if (roadMap_) renderer_.drawCredit();          // screen space, bottom-left of the map
    ui_.setStatus(searchStatus());
    ui_.setMessage(message_);
    ui_.setLegs(legLabels());
    std::vector<UI::RaceRow> raceRows;             // W4: empty unless racing
    for (int i = 0; i < race_.size(); ++i)
        raceRows.push_back({race_.runner(i).name(), race_.runner(i).stats(), race_.done(i), race_.place(i), race_.cheapest(i)});
    ui_.setRaceStats(std::move(raceRows));
    settings_ = ui_.draw(shownStats(), PathfinderFactory::names(), modeNames());
    rlImGuiEnd();

    EndDrawing();
}

// W4 race mode: the same map in every tile, each with its own search, then the dividers.
// All tiles share the camera, so they zoom and pan together. The labels come later (drawRaceLabels).
void App::drawRace(const Graph& g) {
    for (int i = 0; i < race_.size(); ++i) {
        renderer_.beginWorld(i);
        if (roadMap_) renderer_.drawGraph(*roadMap_);
        else renderer_.drawMap(map_);
        renderer_.drawSearch(g, race_.runner(i));
        if (race_.done(i)) renderer_.drawPath(g, race_.runner(i).path());
        renderer_.drawMarkers(g, start_, goal_);
        renderer_.endWorld();
    }
    renderer_.drawDividers();
}

// W4: each tile's name, "N nodes, cost X" and badge. Call inside the ImGui frame.
void App::drawRaceLabels() {
    static const char* const kPlaces[] = {"", "1st", "2nd", "3rd", "4th", "5th", "6th"};
    for (int i = 0; i < race_.size(); ++i) {
        const Pathfinder& r = race_.runner(i);
        std::string detail = std::to_string(r.stats().nodesExpanded) + " nodes";
        if (race_.done(i))
            detail += r.path().empty() ? ", no route" : ", cost " + std::to_string(std::lround(r.stats().pathCost));
        const int place = race_.place(i);
        std::string badge = place >= 1 && place <= 6 ? std::string(kPlaces[place]) + " to finish" : "";
        if (race_.cheapest(i)) badge += ", cheapest";
        const Color color = race_.cheapest(i) ? kFrontier : place == 1 ? kStart : kCreditText;
        renderer_.drawRaceLabel(i, r.name(), detail, badge, color);
    }
}

}
