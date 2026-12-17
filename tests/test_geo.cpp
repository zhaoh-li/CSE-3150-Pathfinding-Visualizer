#include <cassert>
#include <iostream>
#include <nlohmann/json.hpp>
#include <unordered_set>
#include <filesystem>
#include <fstream>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include "geo/GeoTypes.h"
#include "geo/OsmLoader.h"
#include "geo/Places.h"
#include "geo/RoadGraphBuilder.h"
#include "io/MapIO.h"
#include "gen/Generator.h"
#include "core/Algorithm.h"
#include "core/FindPath.h"
#include <cmath>
#include <iomanip>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// ---- Road graph tests (week 2) ----

static pf::OsmPoint at(long long id, double lat, double lon) { return {id, {lat, lon}}; }

// Small maps worked out by hand
static void testRoadGraphBuilder() {
    // 0.001 degrees of latitude is 6,371,000 m * 0.001 * pi / 180 = 111.19 m
    const pf::Cost d = pf::RoadGraphBuilder::haversine({41.800, -72.250}, {41.801, -72.250});
    assert(std::fabs(d - 111.19f) < 0.05f);

    // Two roads sharing point 2 are joined there; a separate two-point road (20-21) is dropped.
    // The small road is added first, so "keep the first piece" would be caught.
    pf::RoadGraphBuilder b;
    b.addRoad({at(20, 41.900, -72.100), at(21, 41.901, -72.100)});
    b.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)});
    b.addRoad({at(2, 41.801, -72.250), at(3, 41.801, -72.249)});
    pf::RoadMap m = b.build();
    assert(m.graph.nodeCount() == 3);                        // IDs 0, 1, 2: no gaps
    assert(!b.nodeOf(20) && !b.nodeOf(21));                  // the smaller piece is gone
    const pf::NodeId n1 = *b.nodeOf(1), n2 = *b.nodeOf(2), n3 = *b.nodeOf(3);
    assert(m.graph.neighbors(n2).size() == 2);               // the shared point links both roads
    assert(m.graph.neighbors(n1).size() == 1 && m.graph.neighbors(n1)[0].to == n2);   // both ways
    assert(std::fabs(m.graph.neighbors(n1)[0].weight - 111.19f / (5 / 3.6f)) < 0.05f);   // seconds at 5 km/h

    // North is up (smaller y) and east is right (bigger x)
    assert(m.graph.node(n2).y < m.graph.node(n1).y);
    assert(m.graph.node(n3).x > m.graph.node(n2).x);

    // nearestNode on each node's own position finds that node
    pf::Places places;
    for (pf::NodeId id = 0; id < m.graph.nodeCount(); ++id)
        assert(places.nearestNode(m, m.graph.node(id).x, m.graph.node(id).y) == id);

    // Two different points at the very same spot still connect (no 0 m edge)
    pf::RoadGraphBuilder same;
    same.addRoad({at(1, 41.8, -72.25), at(2, 41.8, -72.25), at(3, 41.801, -72.25)});
    assert(same.build().graph.nodeCount() == 3);

    // Nothing added gives an empty map; a missing file gives nothing
    assert(pf::RoadGraphBuilder().build().graph.nodeCount() == 0);
    assert(!pf::OsmLoader::load("no_such_file.json", pf::TravelMode::Walk).has_value());
    std::cout << "Road graph builder tests passed!" << std::endl;
}

// How many nodes a search from node 0 reaches, along the edges or against them
static int reachedFrom0(const pf::Graph& g, bool againstEdges) {
    pf::Graph r;
    for (pf::NodeId id = 0; id < g.nodeCount(); ++id) r.addNode();
    for (pf::NodeId id = 0; id < g.nodeCount(); ++id)
        for (const pf::Edge& e : g.neighbors(id)) {
            if (againstEdges) r.addEdge(e.to, id, e.weight);
            else r.addEdge(id, e.to, e.weight);
        }
    // BFS toward an extra node that nothing reaches: it explores everything it can, then stops
    const pf::NodeId unreachable = r.addNode();
    pf::BFS bfs;
    assert(pf::findPath(bfs, r, 0, unreachable).empty());
    return bfs.stats().nodesExpanded;
}

// The campus map in both modes: positive weights, and every node can reach every other
static void testCampusGraph() {
    std::optional<pf::RoadMap> walk = pf::OsmLoader::load("data/uconn_storrs_roads.json", pf::TravelMode::Walk);
    std::optional<pf::RoadMap> drive = pf::OsmLoader::load("data/uconn_storrs_roads.json", pf::TravelMode::Drive);
    assert(walk && drive);
    const int nw = walk->graph.nodeCount(), nd = drive->graph.nodeCount();
    std::cout << "Campus road graph: " << nw << " nodes walking, " << nd << " driving" << std::endl;
    assert(nw == 8273);                                       // the largest of the 8 groups, as in week 2
    assert(nd > 100 && nd < nw);                              // footpaths are gone when driving

    for (const pf::RoadMap* m : {&*walk, &*drive}) {
        const int n = m->graph.nodeCount();
        for (pf::NodeId id = 0; id < n; ++id)
            for (const pf::Edge& e : m->graph.neighbors(id)) assert(e.weight > 0);
        assert(reachedFrom0(m->graph, false) == n);           // 0 reaches everyone...
        assert(reachedFrom0(m->graph, true) == n);            // ...and everyone reaches 0
    }
    assert(std::fabs(walk->heuristicScale - 1 / (5 / 3.6f)) < 1e-4f);
    assert(std::fabs(drive->heuristicScale - 1 / (50 / 3.6f)) < 1e-4f);

    // Some campus roads are one-way when driving: at least one edge has no edge back
    int oneWayEdges = 0;
    for (pf::NodeId id = 0; id < nd; ++id)
        for (const pf::Edge& e : drive->graph.neighbors(id)) {
            bool back = false;
            for (const pf::Edge& r : drive->graph.neighbors(e.to)) back = back || r.to == id;
            if (!back) ++oneWayEdges;
        }
    std::cout << "  one-way edges when driving: " << oneWayEdges << std::endl;
    assert(oneWayEdges > 0);
}

// Writes a small Overpass-style file for the loader tests and returns its path
static std::string writeFile(const std::string& name, const std::string& text) {
    const std::string dir = std::string(PF_TEST_TMP) + "/geo_tmp";
    std::filesystem::create_directories(dir);
    std::ofstream(dir + "/" + name) << text;
    return dir + "/" + name;
}

static bool hasEdge(const pf::Graph& g, pf::NodeId a, pf::NodeId b) {
    for (const pf::Edge& e : g.neighbors(a))
        if (e.to == b) return true;
    return false;
}

// Walk vs drive on small hand-made maps
static void testTravelModes() {
    // A one-way loop 1 -> 2 -> 3 -> 1, plus a two-way street 3 - 4, plus a footpath 4 - 5
    auto build = [](pf::TravelMode mode, pf::RoadGraphBuilder& b) {
        b = pf::RoadGraphBuilder(mode);
        b.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250), at(3, 41.801, -72.249), at(1, 41.800, -72.250)},
                  true, "residential", "Loop Road");
        b.addRoad({at(3, 41.801, -72.249), at(4, 41.802, -72.249)}, false, "primary", "Main Street");
        b.addRoad({at(4, 41.802, -72.249), at(5, 41.803, -72.249)}, false, "footway", "");
        return b.build();
    };
    pf::RoadGraphBuilder w, d;
    const pf::RoadMap walk = build(pf::TravelMode::Walk, w);
    const pf::RoadMap drive = build(pf::TravelMode::Drive, d);

    assert(walk.graph.nodeCount() == 5 && drive.graph.nodeCount() == 4);   // no footpath when driving
    assert(!d.nodeOf(5) && w.nodeOf(5));
    assert(hasEdge(drive.graph, *d.nodeOf(1), *d.nodeOf(2)) && !hasEdge(drive.graph, *d.nodeOf(2), *d.nodeOf(1)));
    assert(hasEdge(walk.graph, *w.nodeOf(1), *w.nodeOf(2)) && hasEdge(walk.graph, *w.nodeOf(2), *w.nodeOf(1)));
    assert(hasEdge(drive.graph, *d.nodeOf(4), *d.nodeOf(3)));                // two-way street stays two-way

    // Weight = meters / speed: 111.19 m at 50 km/h when driving, at 5 km/h when walking
    for (const pf::Edge& e : drive.graph.neighbors(*d.nodeOf(3)))
        if (e.to == *d.nodeOf(4)) assert(std::fabs(e.weight - 111.19f / (50 / 3.6f)) < 0.01f);
    for (const pf::Edge& e : walk.graph.neighbors(*w.nodeOf(3)))
        if (e.to == *w.nodeOf(4)) assert(std::fabs(e.weight - 111.19f / (5 / 3.6f)) < 0.05f);

    // Driving keeps only nodes that can get back: a one-way dead end (6) is dropped
    pf::RoadGraphBuilder dead(pf::TravelMode::Drive);
    dead.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)}, false, "residential", "");
    dead.addRoad({at(2, 41.801, -72.250), at(6, 41.802, -72.250)}, true, "residential", "");
    assert(dead.build().graph.nodeCount() == 2 && !dead.nodeOf(6));

    // Road types not in the speed table are left out in both modes
    assert(pf::RoadGraphBuilder::speedFor("motorway", pf::TravelMode::Walk) == 0);
    assert(pf::RoadGraphBuilder::speedFor("steps", pf::TravelMode::Drive) == 0);

    // Through the loader: oneway=-1 runs against the point order; footpaths only -> nothing when driving
    const std::string nodes = R"({"type":"node","id":1,"lat":41.800,"lon":-72.250},
                                 {"type":"node","id":2,"lat":41.801,"lon":-72.250},
                                 {"type":"node","id":3,"lat":41.801,"lon":-72.249})";
    const std::string reversed = writeFile("reversed.json", R"({"elements":[)" + nodes + R"(,
        {"type":"way","id":10,"nodes":[1,2,3,1],"tags":{"highway":"residential","oneway":"-1"}}]})");
    std::optional<pf::RoadMap> r = pf::OsmLoader::load(reversed, pf::TravelMode::Drive);
    assert(r && r->graph.nodeCount() == 3);
    // Every node has exactly one way out, and from point 1 (the south one) it goes to point 3
    // (the east one), not to point 2: 1 -> 3 -> 2 -> 1, against the listed order 1, 2, 3
    for (pf::NodeId id = 0; id < 3; ++id) assert(r->graph.neighbors(id).size() == 1);
    pf::NodeId south = 0, east = 0;
    for (pf::NodeId id = 1; id < 3; ++id) {
        if (r->graph.node(id).y > r->graph.node(south).y) south = id;
        if (r->graph.node(id).x > r->graph.node(east).x) east = id;
    }
    assert(r->graph.neighbors(south)[0].to == east);
    const std::string footOnly = writeFile("foot_only.json", R"({"elements":[)" + nodes + R"(,
        {"type":"way","id":11,"nodes":[1,2,3],"tags":{"highway":"footway"}}]})");
    assert(!pf::OsmLoader::load(footOnly, pf::TravelMode::Drive));
    assert(pf::OsmLoader::load(footOnly, pf::TravelMode::Walk));
    std::cout << "Travel mode tests passed!" << std::endl;
}

// Places: coords match the IDs, places snap to the nearest node, and a missing or broken
// places.json still loads the roads
static void testPlaces() {
    for (pf::TravelMode mode : {pf::TravelMode::Walk, pf::TravelMode::Drive}) {
        std::optional<pf::RoadMap> m = pf::OsmLoader::load("data/uconn_storrs_roads.json", mode);
        assert(m && static_cast<int>(m->coords.size()) == m->graph.nodeCount());   // no ID gaps
        assert(m->places.size() == 8);
        pf::Places places;
        const bool walking = mode == pf::TravelMode::Walk;
        if (walking) std::cout << "Places (meters from the place to its road node, walking / driving):\n";
        for (const auto& [name, node] : m->places) {
            assert(node >= 0 && node < m->graph.nodeCount());
            const pf::Node& n = m->graph.node(node);
            assert(places.nearestNode(*m, n.x, n.y) == node);  // its own position finds it again
        }
        if (!walking) continue;
        std::optional<pf::RoadMap> d = pf::OsmLoader::load("data/uconn_storrs_roads.json", pf::TravelMode::Drive);
        std::ifstream file("data/places.json");
        for (const auto& entry : nlohmann::json::parse(file)) {
            const std::string name = entry["name"];
            const pf::LatLon where{entry["lat"], entry["lon"]};
            const pf::Cost walk = pf::RoadGraphBuilder::haversine(where, m->coords[m->places.at(name)]);
            const pf::Cost drive = pf::RoadGraphBuilder::haversine(where, d->coords[d->places.at(name)]);
            std::cout << std::fixed << std::setprecision(0) << "  " << std::left << std::setw(25) << name << std::right
                      << std::setw(5) << walk << " / " << std::setw(4) << drive << "\n";
            assert(walk < 150);                                 // every place is near a walkable road
        }
    }

    // Same name again replaces it; a place snaps to the node at its own position
    pf::RoadGraphBuilder b;
    b.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)});
    pf::RoadMap small = b.build();
    pf::Places places;
    places.add(small, "Here", {41.8004, -72.250});
    assert(small.places.at("Here") == *b.nodeOf(1));
    places.add(small, "Here", {41.8009, -72.250});
    assert(small.places.size() == 1 && small.places.at("Here") == *b.nodeOf(2));

    // A road file with no places.json next to it, and one with a broken places.json
    const std::string road = R"({"elements":[{"type":"node","id":1,"lat":41.800,"lon":-72.250},
        {"type":"node","id":2,"lat":41.801,"lon":-72.250},
        {"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"residential"}}]})";
    std::filesystem::create_directories(std::string(PF_TEST_TMP) + "/geo_tmp/no_places");
    std::filesystem::create_directories(std::string(PF_TEST_TMP) + "/geo_tmp/broken_places");
    const std::string noPlaces = writeFile("no_places/roads.json", road);
    std::filesystem::remove(std::string(PF_TEST_TMP) + "/geo_tmp/no_places/places.json");
    const std::string broken = writeFile("broken_places/roads.json", road);
    writeFile("broken_places/places.json", R"([{"name": "Good", "lat": 41.8, "lon": -72.25}, {"name": "Bad"}])");
    for (const std::string& path : {noPlaces, broken}) {
        std::optional<pf::RoadMap> m = pf::OsmLoader::load(path, pf::TravelMode::Walk);
        assert(m && m->graph.nodeCount() == 2 && m->places.empty());
    }
    std::cout << "Place tests passed!" << std::endl;
}

// Street names and route stats, on a map worked out by hand and on the campus
static void testRouteStats() {
    // 1 -> 2 -> 3 on "Main Street" (two edges, one name), then 3 -> 4 on an unnamed footpath.
    // Each edge is 0.001 degrees of latitude: 111.19 m, and 80.06 s at 5 km/h.
    pf::RoadGraphBuilder b;
    b.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250), at(3, 41.802, -72.250)}, false, "residential", "Main Street");
    b.addRoad({at(3, 41.802, -72.250), at(4, 41.803, -72.250)}, false, "footway", "");
    pf::RoadMap m = b.build();
    const pf::NodeId n1 = *b.nodeOf(1), n2 = *b.nodeOf(2), n3 = *b.nodeOf(3), n4 = *b.nodeOf(4);
    assert(m.streetOf.at({n1, n2}) == "Main Street" && m.streetOf.at({n2, n1}) == "Main Street");
    assert(m.streetOf.at({n3, n4}) == "Footpath");
    // Only the footway's two directions are footpaths
    assert((m.footpaths == std::set<std::pair<pf::NodeId, pf::NodeId>>{{n3, n4}, {n4, n3}}));
    // Where a footway and a street join the same two points, the cheaper road decides (walking: the
    // first one added, since both are 5 km/h); when driving the footway isn't there at all
    for (pf::TravelMode mode : {pf::TravelMode::Walk, pf::TravelMode::Drive}) {
        pf::RoadGraphBuilder both(mode);
        both.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)}, false, "residential", "Main Street");
        both.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)}, false, "footway", "");
        assert(both.build().footpaths.empty());
    }
    pf::RoadGraphBuilder footFirst;
    footFirst.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)}, false, "footway", "");
    footFirst.addRoad({at(1, 41.800, -72.250), at(2, 41.801, -72.250)}, false, "residential", "Main Street");
    const pf::RoadMap ff = footFirst.build();
    assert(ff.footpaths.size() == 2 && ff.streetOf.at({0, 1}) == "Footpath");   // name and type agree

    pf::Places places;
    const pf::RouteStats r = places.describe(m, {n1, n2, n3, n4}, pf::TravelMode::Walk);
    assert(std::fabs(r.meters - 3 * 111.19) < 0.2);
    assert(std::fabs(r.seconds - 3 * 111.19 / (5 / 3.6)) < 0.2);
    assert((r.streets == std::vector<std::string>{"Main Street", "Footpath"}));   // the repeat is merged
    // W4 turn-by-turn: Main Street's two edges become one step of 222 m, then the footpath's 111 m
    assert(r.steps.size() == 2 && r.steps[0].street == "Main Street" && r.steps[1].street == "Footpath");
    assert(std::fabs(r.steps[0].meters - 2 * 111.19) < 0.2 && std::fabs(r.steps[1].meters - 111.19) < 0.1);
    assert(places.describe(m, {}, pf::TravelMode::Walk).steps.empty());
    assert(places.describe(m, {n2}, pf::TravelMode::Walk).steps.empty());
    // An edge with no street name (here: removed from streetOf) stays in the step before it
    pf::RoadMap noName = m;
    noName.streetOf.erase({n2, n3});
    const pf::RouteStats gap = places.describe(noName, {n1, n2, n3, n4}, pf::TravelMode::Walk);
    assert(gap.steps.size() == 2 && std::fabs(gap.steps[0].meters - 2 * 111.19) < 0.2);
    noName.streetOf.erase({n1, n2});                      // and a nameless first edge gets a label
    assert(places.describe(noName, {n1, n2, n3, n4}, pf::TravelMode::Walk).steps.front().street == "Unnamed road");
    const pf::RouteStats none = places.describe(m, {}, pf::TravelMode::Walk);
    assert(none.meters == 0 && none.seconds == 0 && none.streets.empty());
    assert(places.describe(m, {n2}, pf::TravelMode::Walk).meters == 0);

    // On the campus: every edge has a street, and every streetOf entry is a real edge
    for (pf::TravelMode mode : {pf::TravelMode::Walk, pf::TravelMode::Drive}) {
        std::optional<pf::RoadMap> c = pf::OsmLoader::load("data/uconn_storrs_roads.json", mode);
        std::size_t edges = 0;
        for (pf::NodeId id = 0; id < c->graph.nodeCount(); ++id)
            for (const pf::Edge& e : c->graph.neighbors(id)) {
                ++edges;
                assert(c->streetOf.count({id, e.to}));
            }
        assert(c->streetOf.size() == edges);
        // Footpaths are a subset of the edges: many when walking, none when driving
        for (const auto& edge : c->footpaths) assert(c->streetOf.count(edge));
        if (mode == pf::TravelMode::Walk) assert(c->footpaths.size() > edges / 4);
        else assert(c->footpaths.empty());
        for (const auto& [edge, name] : c->streetOf)
            assert(edge.first < c->graph.nodeCount() && edge.second < c->graph.nodeCount() && !name.empty());

        // Library -> South Campus dorm, for checking by hand against a map app
        pf::AStar astar;
        astar.setHeuristicScale(c->heuristicScale);
        const pf::Path route = pf::findPath(astar, c->graph, c->places.at("Library"), c->places.at("Dorm (South Campus)"));
        pf::Dijkstra dijkstra;
        pf::findPath(dijkstra, c->graph, c->places.at("Library"), c->places.at("Dorm (South Campus)"));
        assert(!route.empty() && std::fabs(astar.stats().pathCost - dijkstra.stats().pathCost) < 0.01f);
        const pf::RouteStats s = places.describe(*c, route, mode);
        assert(std::fabs(s.seconds - astar.stats().pathCost) < 0.5);
        std::cout << std::fixed << std::setprecision(0) << "Library -> Dorm (South Campus), "
                  << (mode == pf::TravelMode::Walk ? "walking" : "driving") << ": " << s.meters << " m, "
                  << std::setprecision(1) << s.seconds / 60 << " min\n   via ";
        for (std::size_t i = 0; i < s.streets.size(); ++i) std::cout << (i ? ", " : "") << s.streets[i];
        std::cout << std::endl;

        // W4 turn-by-turn on the real route: the steps cover the whole distance, each street
        // change starts a new step, and no step is empty
        double total = 0;
        for (std::size_t i = 0; i < s.steps.size(); ++i) {
            total += s.steps[i].meters;
            assert(s.steps[i].meters > 0);
            if (i > 0) assert(s.steps[i].street != s.steps[i - 1].street);
        }
        assert(!s.steps.empty() && std::fabs(total - s.meters) < 0.1);
        std::cout << "   " << s.steps.size() << " steps:";
        for (const pf::DirectionStep& step : s.steps)
            std::cout << " " << step.street << " " << std::setprecision(0) << step.meters << " m;";
        std::cout << std::endl;
    }
    std::cout << "Route stats tests passed!" << std::endl;
}

static bool sameMap(const pf::Map& a, const pf::Map& b) {
    if (a.width() != b.width() || a.height() != b.height()) return false;
    for (int y = 0; y < a.height(); ++y)
        for (int x = 0; x < a.width(); ++x)
            if (a.at(x, y) != b.at(x, y)) return false;
    return true;
}

// Saving then loading gives the same map; anything malformed gives nothing
static void testMapIO() {
    // A generated map with every terrain type, plus a hand-made one that isn't square
    pf::CaveGenerator cave;
    pf::Map generated = cave.generate(30, 20, 5);
    generated.set(3, 3, pf::Terrain::Mud);
    generated.set(4, 3, pf::Terrain::Water);
    pf::Map small(3, 2);
    small.set(0, 0, pf::Terrain::Wall);
    small.set(1, 0, pf::Terrain::Mud);
    small.set(2, 1, pf::Terrain::Water);
    for (const pf::Map* m : {&generated, &small}) {
        const std::string path = writeFile("saved_map.txt", "");
        assert(pf::MapIO::save(*m, path));
        std::optional<pf::Map> loaded = pf::MapIO::load(path);
        assert(loaded && sameMap(*m, *loaded));
    }
    std::ifstream saved(std::string(PF_TEST_TMP) + "/geo_tmp/saved_map.txt");
    std::stringstream text;
    text << saved.rdbuf();
    assert(text.str() == "3 2\n#m.\n..w\n");                  // the exact format in TODO_E.md

    // Things that must give nothing
    assert(!pf::MapIO::load(std::string(PF_TEST_TMP) + "/geo_tmp/no_such_map.txt"));
    const std::vector<std::string> bad = {
        "",                        // empty file
        "3\n...\n",              // header with one number
        "3 2 1\n...\n...\n",    // header with three numbers
        "0 2\n\n\n",            // zero width
        "3 2\n...\n",            // too few rows
        "3 2\n...\n....\n",     // a row too long
        "3 2\n...\n..\n",       // a row too short
        "3 2\n...\n.x.\n",      // unknown character
        "3 2\n...\n...\n#\n",  // an extra row
    };
    for (const std::string& t : bad) assert(!pf::MapIO::load(writeFile("bad_map.txt", t)));

    // Fine: trailing empty lines, and Windows line endings
    assert(pf::MapIO::load(writeFile("ok_map.txt", "3 2\n...\n...\n\n\n")));
    std::optional<pf::Map> windows = pf::MapIO::load(writeFile("ok_map.txt", "2 1\r\n#w\r\n"));
    assert(windows && windows->at(0, 0) == pf::Terrain::Wall && windows->at(1, 0) == pf::Terrain::Water);
    std::cout << "MapIO tests passed!" << std::endl;
}

// One known route, to compare with a map app by hand:
// North Eagleville Road, from Storrs Road to Hillside Road (both are road crossings)
static void testKnownRoute() {
    const long long fromOsm = 178285802, toOsm = 178280377;
    std::optional<pf::OsmData> data = pf::OsmLoader::parse("data/uconn_storrs_roads.json");
    assert(data.has_value());
    std::unordered_map<long long, pf::LatLon> position;
    for (const pf::OsmPoint& p : data->points) position[p.osmId] = p.pos;

    pf::RoadGraphBuilder b;
    for (const pf::OsmRoad& road : data->roads) {
        std::vector<pf::OsmPoint> points;
        for (long long id : road.pointIds) points.push_back({id, position.at(id)});
        b.addRoad(points, road.oneWay, road.type, road.name);
    }
    pf::RoadMap m = b.build();
    assert(b.nodeOf(fromOsm) && b.nodeOf(toOsm));

    pf::Dijkstra dijkstra;
    const pf::Path route = pf::findPath(dijkstra, m.graph, *b.nodeOf(fromOsm), *b.nodeOf(toOsm));
    assert(!route.empty());
    const pf::Cost seconds = dijkstra.stats().pathCost;
    const pf::Cost meters = static_cast<pf::Cost>(pf::Places().describe(m, route, pf::TravelMode::Walk).meters);
    const pf::Cost straight = pf::RoadGraphBuilder::haversine(position.at(fromOsm), position.at(toOsm));
    assert(meters >= straight && meters <= 2 * straight);     // a real route: longer, but not wildly

    const pf::LatLon a = position.at(fromOsm), z = position.at(toOsm);
    std::cout << std::fixed << std::setprecision(6)
              << "Known route (compare with a map app, walking):\n"
              << "  from " << a.lat << ", " << a.lon << "  (Storrs Rd / N Eagleville Rd)\n"
              << "  to   " << z.lat << ", " << z.lon << "  (Hillside Rd / N Eagleville Rd)\n"
              << std::setprecision(0) << "  route " << meters << " m, straight line " << straight << " m, "
              << route.size() << " points, " << seconds / 60 << " min walking" << std::endl;
}

int main() {
    // Create a small example of JSON data
    nlohmann::json data = {
        {"type", "node"},
        {"id", 12345},
        {"lat", 41.807},
        {"lon", -72.252}
    };

    // Verify that C++ can read the values
    assert(data["type"] == "node");
    assert(data["id"] == 12345);

    std::cout << "JSON library working!" << std::endl;

    pf::LatLon location{41.807, -72.252};

    pf::OsmPoint point{12345, location};

    assert(point.osmId == 12345);
    assert(point.pos.lat == 41.807);
    assert(point.pos.lon == -72.252);

    std::cout << "GeoTypes working!" << std::endl;


    auto map = pf::OsmLoader::parse(
        "data/uconn_storrs_roads.json"
    );

    assert(map.has_value());

    std::cout << "Nodes loaded: "
            << map->points.size()
            << std::endl;
    std::cout << "Roads loaded: "
          << map->roads.size()
          << std::endl;

    assert(!map->roads.empty());


    std::unordered_set<long long> nodeIds;

    // Store every existing node ID
    for (const auto& point : map->points) {
        nodeIds.insert(point.osmId);
    }

    // Count roads that reference missing nodes
    int invalidRoads = 0;

    for (const auto& road : map->roads) {
        for (long long id : road.pointIds) {
            if (nodeIds.count(id) == 0) {
                invalidRoads++;
                break;
            }
        }
    }

    std::cout << "Invalid roads: "
            << invalidRoads << std::endl;

    assert(invalidRoads == 0);


    const std::unordered_set<std::string> allowedTypes = {
        "footway", "path", "pedestrian", "steps",
        "residential", "living_street", "unclassified",
        "service", "tertiary", "secondary", "primary"
    };

    int invalidTypes = 0;

    for (const auto& road : map->roads) {
        if (allowedTypes.count(road.type) == 0) {
            invalidTypes++;
        }
    }

    std::cout << "Invalid highway types: "
            << invalidTypes << std::endl;

    assert(invalidTypes == 0);


    // Test files go in the system temp folder, so the test works from any build folder
    const std::string invalidPath =
        (std::filesystem::temp_directory_path() / "invalid_osm.json").string();
    const std::string missingNodePath =
        (std::filesystem::temp_directory_path() / "missing_node_osm.json").string();

    {
        // Create a deliberately broken JSON file
        std::ofstream file(invalidPath);
        file << "{\"elements\": [";
    }

    // Try to read the broken file
    auto invalidMap = pf::OsmLoader::parse(
        invalidPath
    );

    // The parser should reject it
    assert(!invalidMap.has_value());

    std::cout << "Malformed JSON test passed!" << std::endl;



    {
        std::ofstream file(missingNodePath);

        file << R"({
            "elements": [
                {"type": "node", "id": 101, "lat": 41.8, "lon": -72.2},
                {"type": "node", "id": 102, "lat": 41.9, "lon": -72.3},

                {
                    "type": "way",
                    "id": 500,
                    "nodes": [101, 102],
                    "tags": {"highway": "residential"}
                },

                {
                    "type": "way",
                    "id": 501,
                    "nodes": [101, 999],
                    "tags": {"highway": "residential"}
                }
            ]
        })";
    }

    auto testMap = pf::OsmLoader::parse(
        missingNodePath
    );

    assert(testMap.has_value());

    std::cout << "Test nodes: "
            << testMap->points.size() << std::endl;

    std::cout << "Test roads: "
            << testMap->roads.size() << std::endl;

    assert(testMap->points.size() == 2);
    assert(testMap->roads.size() == 1);

    std::cout << "Missing node test passed!" << std::endl;


    std::unordered_map<long long, std::vector<long long>> neighbors;

    // Connect consecutive points belonging to each road
    for (const auto& road : map->roads) {
        for (long long id : road.pointIds) {
            neighbors.try_emplace(id);
        }

        for (size_t i = 1; i < road.pointIds.size(); i++) {
            long long a = road.pointIds[i - 1];
            long long b = road.pointIds[i];

            neighbors[a].push_back(b);
            neighbors[b].push_back(a);
        }
    }

    // Find the connected road groups using BFS
    std::unordered_set<long long> visited;
    size_t largestComponent = 0;
    int components = 0;

    for (const auto& entry : neighbors) {
        long long start = entry.first;

        if (visited.count(start) != 0) {
            continue;
        }

        components++;
        size_t componentSize = 0;

        std::queue<long long> q;
        q.push(start);
        visited.insert(start);

        while (!q.empty()) {
            long long current = q.front();
            q.pop();
            componentSize++;

            for (long long next : neighbors.at(current)) {
                if (visited.insert(next).second) {
                    q.push(next);
                }
            }
        }

        if (componentSize > largestComponent) {
            largestComponent = componentSize;
        }
    }

    std::cout << "Connected road groups: "
            << components << std::endl;

    std::cout << "Largest connected group: "
            << largestComponent << " nodes" << std::endl;

    std::cout << "Nodes used by roads: "
            << neighbors.size() << std::endl;

    assert(largestComponent > 1);

    testRoadGraphBuilder();
    testCampusGraph();
    testTravelModes();
    testPlaces();
    testRouteStats();
    testMapIO();
    testKnownRoute();
    return 0;
}
