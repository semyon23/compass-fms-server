#include "api/MapApplicationJson.hpp"
#include "maps/Connectivity.hpp"
#include "maps/DraftMap.hpp"
#include "unit_tests/warehouse.hpp"
#include "maps/MapAccess.hpp"
#include "maps/PlanningMaps.hpp"
#include "planning/tests/MapFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>

namespace fleet_control::planning::maps_test {
namespace {

nlohmann::json editor_body() {
    return nlohmann::json::parse(R"({
        "width": 24, "height": 16, "meta": {"resolution": 1, "origin": [-2,-2]},
        "waypoints": [{"id":"A","u":2,"v":14},{"id":"B","u":6,"v":14},{"id":"C","u":10,"v":14}],
        "edges": [{"id":"ab","from":"A","to":"B"},{"id":"bc","from":"B","to":"C"}]
    })");
}

TEST_CASE("A one-way trap also cuts off the station beyond it") {
    auto body = editor_body();
    body["edges"].push_back({{"id","ba"}, {"from","B"}, {"to","A"}});
    body["stations"] = nlohmann::json::array({
        {{"id","dock"}, {"kind","loading"}, {"u",11}, {"v",12}, {"interactionNodeIds", {"C"}}}
    });
    const auto floor = environment::prepare_map({"floor", 1, 1}, body).value();
    REQUIRE(floor.network().component_count == 1);
    const auto warnings = environment::connectivity_warnings(floor.network());
    REQUIRE(warnings.size() == 2);
    CHECK(warnings[0].ends_with("C"));
    CHECK(warnings[1].contains("station dock"));

    SECTION("an open return route restores access") {
        body["edges"].push_back({{"id","cb"}, {"from","C"}, {"to","B"}});
        const auto connected = environment::prepare_map({"floor", 2, 2}, body).value();
        CHECK(environment::connectivity_warnings(connected.network()).empty());
    }
    SECTION("a draft with an incomplete station still warns the editor") {
        body["stations"][0].erase("kind");
        REQUIRE_FALSE(environment::prepare_map({"floor", 2, 2}, body));
        CHECK(environment::draft_warnings(read_draft("floor", 2, body)) == warnings);
    }
}

struct Catalog {
    PlanningRegistry registry;
    std::vector<std::string> warnings;
    PlanningMaps maps{registry, [this](const auto&, const auto& reason) { warnings.push_back(reason); }};

    Catalog() {
        maps.set_registry_ready(true);
        maps.save("floor", 7, editor_body());
    }

    MapPlanningContext& occupied() {
        auto* map = maps.with_profile("floor", "R6", fixture::profile().geometry);
        REQUIRE(map);
        maps.received("floor", "R6");
        REQUIRE(map->environment().id == original);
        driving(*map);
        review(*map);
        REQUIRE(map->state().reservations.robots.at("R6").route);
        return *map;
    }
};

TEST_CASE("A warehouse with alternating aisles keeps both cross aisles in the editor and planning network") {
    const auto body = generate_warehouse({.aisles = 4, .nodes_per_aisle = 6, .stations = 0});
    REQUIRE(validate_map(body).errors.empty());
    const auto draft = read_draft("floor", 1, body);
    CHECK(draft.nodes.size() == 24);
    CHECK(environment::draft_warnings(draft).empty());
    const auto floor = environment::prepare_map({"floor", 1, 1}, body).value();
    CHECK(floor.network().nodes.size() == draft.nodes.size());
    CHECK(environment::connectivity_warnings(floor.network()).empty());
}

TEST_CASE("Draft validation keeps the speed restriction and station entrances without a router") {
    auto body = editor_body();
    body["edges"][0]["maxSpeed"] = 0;
    REQUIRE_FALSE(validate_map(body).errors.empty());
    body["edges"][0]["maxSpeed"] = 1.;
    body["stations"] = nlohmann::json::array({
        {{"id","dock"}, {"kind","loading"}, {"u",11}, {"v",12}, {"interactionNodeIds", {"B","C"}}}
    });
    REQUIRE(validate_map(body).errors.empty());
    const auto draft = read_draft("floor", 2, body);
    CHECK(draft.arrival_nodes(draft.find_node("dock").value()) ==
          std::vector<std::uint32_t>{draft.find_node("B").value(), draft.find_node("C").value()});
    CHECK(draft.arrival_nodes(0) == std::vector<std::uint32_t>{0});
}

TEST_CASE("The queue uses only the station rules of the prepared environment") {
    Catalog catalog;
    auto& maps = catalog.maps;
    const auto previous = maps.context("floor")->environment().id;
    auto body = editor_body();
    body["stations"] = nlohmann::json::parse(R"([{
        "id":"dock","kind":"loading","u":11,"v":12,"interactionNodeIds":["C"],
        "compassRequirements":{"version":1,"station":{"allowedRobotIds":["R6"]}}
    }])");
    int updates = 0;
    maps.on_prepared = [&](const std::string& id) {
        ++updates;
        const auto& target = maps.context(id)->assignment_environment();
        const auto* rules = maps.stations(target.id);
        REQUIRE(rules);
        const auto& allowed = rules->at("dock").station.allowed_robot_ids;
        REQUIRE(allowed);
        CHECK(*allowed == std::vector<std::string>{"R6"});
    };
    maps.save("floor", 8, body);
    CHECK(updates == 1);
    CHECK_FALSE(maps.stations(previous));
    const auto current = maps.context("floor")->environment().id;
    maps.suspend("floor");
    CHECK_FALSE(maps.stations(current));
}

TEST_CASE("Control and the prepared network share rotated coordinates and a world heading") {
    Catalog catalog;
    auto body = editor_body();
    body["meta"]["origin"] = {-2., -2., std::numbers::pi / 2.};
    body["waypoints"][1]["theta"] = 0.25;
    const auto graph = read_draft("floor", 8, body);
    catalog.maps.save("floor", 8, body);
    CHECK_FALSE(catalog.maps.position("floor", 7, "B"));
    CHECK_FALSE(catalog.maps.position("floor", 8, "unknown"));
    const auto point = catalog.maps.position("floor", 8, "B").value();
    CHECK(std::abs(point.x + 4.) < 1e-9);
    CHECK(std::abs(point.y - 4.) < 1e-9);
    CHECK(point.theta == 0.25);
    const auto& draft_node = graph.nodes.at(graph.find_node("B").value());
    CHECK(point.x == draft_node.x);
    CHECK(point.y == draft_node.y);
    catalog.maps.suspend("floor");
    CHECK_FALSE(catalog.maps.position("floor", 8, "B"));
}

TEST_CASE("A map edit and position command exclude each other across RPC waits") {
    MapAccess access;
    {
        auto position = access.position("floor");
        REQUIRE(position);
        auto second = access.position("floor");
        REQUIRE(second);
        CHECK_FALSE(access.edit("floor"));
        CHECK(access.edit("annex").has_value());
    }
    auto edit = access.edit("floor");
    REQUIRE(edit);
    CHECK_FALSE(access.position("floor"));
    CHECK_FALSE(access.edit("floor"));
}

TEST_CASE("A lost write reply blocks both another edit and positioning until authoritative readback") {
    MapAccess access;
    {
        auto edit = access.edit("floor");
        REQUIRE(edit);
        access.mark_uncertain("floor");
    }
    CHECK(access.uncertain("floor"));
    CHECK_FALSE(access.position("floor"));
    CHECK_FALSE(access.edit("floor"));
    CHECK(access.position("annex").has_value());
    access.reconciled("floor");
    CHECK(access.position("floor").has_value());
}

TEST_CASE("Deleting an empty map and recreating version one never reuses a snapshot identity") {
    PlanningRegistry registry;
    PlanningMaps maps{registry, [](const auto&, const auto&) {}};
    maps.set_registry_ready(true);
    maps.save("floor", 1, editor_body());
    const auto old = registry.find("floor")->environment().id;
    maps.remove("floor");
    CHECK_FALSE(registry.find("floor"));
    maps.save("floor", 1, editor_body());
    const auto& next = registry.find("floor")->environment().id;
    CHECK(old.map_id == next.map_id);
    CHECK(old.map_version == next.map_version);
    CHECK(old.revision != next.revision);
}

TEST_CASE("A lost write reply or an invalid document keeps the issued route and invalidates worker replies") {
    Catalog catalog;
    auto& map = catalog.occupied();
    const auto prior = map.state();
    const auto running = map.begin(fixture::context).value();
    SECTION("outcome unknown") { catalog.maps.suspend("floor"); }
    SECTION("unusable record") { catalog.maps.save("floor", 8, nlohmann::json::object()); }
    SECTION("registry unavailable") { catalog.maps.set_registry_ready(false); }
    SECTION("attempted reuse while obligations remain") {
        catalog.maps.remove("floor");
        catalog.maps.save("floor", 1, editor_body());
        REQUIRE_FALSE(catalog.warnings.empty());
        const auto status = catalog.maps.application("floor");
        CHECK(status.state == ApplicationState::Failed);
        CHECK_FALSE(status.active);
    }
    fails_with(map.finish(running->assess({256}), 2s), MapFailure::OutdatedResult);
    fails_with(map.begin(fixture::context), MapFailure::IncompleteInputs);
    CHECK(map.state() == prior);
    CHECK(map.environment().id == original);
}

TEST_CASE("Readback of a compatible version rebuilds the protected route before activation") {
    Catalog catalog;
    auto& map = catalog.occupied();
    const auto prior = map.state();
    const auto old = map.begin(fixture::context).value();
    catalog.maps.suspend("floor");
    catalog.maps.save("floor", 8, editor_body());
    REQUIRE(map.has_replacement());
    CHECK(map.environment().id == original);
    const auto pending = map_application_json("floor", "instance", catalog.maps.application("floor"));
    CHECK(pending.at("savedVersion") == 8);
    CHECK(pending.at("activeVersion") == 7);
    CHECK(pending.at("network").at("version") == 7);
    CHECK(pending.at("applicationStatus") == "PENDING");
    CHECK(pending.at("validation").at("status") == "PASSED");
    fails_with(map.finish(old->assess({256}), 2s), MapFailure::OutdatedResult);
    CHECK(map.state() == prior);
    const auto candidate = map.begin_replacement(fixture::context).value();
    REQUIRE(map.finish(candidate->assess({256}), 2s).has_value());
    CHECK(map.environment().id.map_version == 8);
    const auto applied = map_application_json("floor", "instance", catalog.maps.application("floor"));
    CHECK(applied.at("applicationStatus") == "ACTIVE");
    CHECK(applied.at("network").at("version") == 8);
    CHECK(applied.at("activeRevision") == map.environment().id.revision);
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK(route->base_end == 1);
    CHECK(route->edges == std::vector<std::string>{"ab"});
}

TEST_CASE("Changed geometry under an issued base cannot be activated") {
    Catalog catalog;
    auto& map = catalog.occupied();
    const auto prior = map.state();
    auto moved = editor_body();
    moved["waypoints"][1]["u"] = 7;
    catalog.maps.save("floor", 8, std::move(moved));
    fails_with(map.begin_replacement(fixture::context), MapFailure::IncompatibleRoute);
    const auto failure = catalog.maps.application("floor");
    CHECK(failure.state == ApplicationState::Failed);
    CHECK(failure.validated);
    REQUIRE(failure.activation_error);
    CHECK(failure.activation_error->code == "INCOMPATIBLE_ROUTE");
    CHECK(failure.activation_error->related == "R6");
    const auto response = map_application_json("floor", "instance", failure);
    CHECK(response.at("applicationError").at("code") == "INCOMPATIBLE_ROUTE");
    CHECK(response.at("validation").at("issues").empty());
    CHECK(map.environment().id == original);
    CHECK(map.state() == prior);
}

TEST_CASE("The initial roster prepares geometry once after all its passports arrive") {
    Catalog catalog;
    auto& maps = catalog.maps;
    auto& map = *catalog.registry.find("floor");
    const auto first = map.environment().id;
    maps.wait_for("floor", "R6");
    maps.wait_for("floor", "R7");
    REQUIRE(maps.with_profile("floor", "R6", fixture::profile().geometry));
    maps.received("floor", "R6");
    CHECK_FALSE(map.inputs_available());
    CHECK(map.environment().id == first);
    auto second = fixture::profile().geometry;
    second.id = "R7/12345";
    REQUIRE(maps.with_profile("floor", "R7", second));
    maps.received("floor", "R7");
    CHECK(map.inputs_available());
    CHECK(map.environment().id.revision == first.revision + 1);
    CHECK(map.environment().profiles().size() == 2);
}

TEST_CASE("Publication checks the nine editor documents without migrating the originals") {
    for (const std::string name : {"01-legacy", "02-turn-07", "03-turn-20", "04-turn-49", "05-stations",
                                   "06-no-through", "07-invalid", "08-unknown", "09-spur"}) {
        CAPTURE(name);
        std::ifstream input(std::filesystem::path{EDITOR_MAPS_DIR} / (name + ".compass.json"));
        REQUIRE(input.is_open());
        const auto body = nlohmann::json::parse(input).at("map");
        const auto id = body.at("id").get<std::string>();
        const auto version = body.at("version").get<std::uint32_t>();
        Catalog catalog;
        const auto before = inspect_map({id, version, 0}, body);
        catalog.maps.save(id, version, body);
        const auto snapshot = catalog.maps.application(id);
        if (name == "07-invalid" || name == "08-unknown") {
            CHECK_FALSE(before.check.errors.empty());
            CHECK(snapshot.state == ApplicationState::Failed);
            CHECK_FALSE(snapshot.active);
            REQUIRE_FALSE(snapshot.issues.empty());
            if (name == "08-unknown") {
                CHECK(snapshot.issues.front().object_id == "T");
                CHECK(snapshot.issues.front().field == "compassNode.version");
                CHECK(snapshot.issues.front().code == "UNSUPPORTED_VERSION");
            }
        } else {
            CHECK(before.check.errors.empty());
            REQUIRE(snapshot.active);
            CHECK(snapshot.state == ApplicationState::Active);
            const auto* document = catalog.maps.document(snapshot.active->id);
            REQUIRE(document);
            CHECK(*document == body);
        }
    }
}

TEST_CASE("Station restrictions are checked before save and on readback") {
    auto body = editor_body();
    body["stations"] = nlohmann::json::parse(R"([{
        "id":"dock","kind":"loading","u":11,"v":12,"interactionNodeIds":["C"],
        "compassRequirements":{"version":1,"station":{"maxLoadMassKg":600,"vendorKey":true},
                               "approaches":{"C":{"allowedRobotIds":[]}}}
    }])");
    auto& rules = body["stations"][0]["compassRequirements"];
    SECTION("unknown keys survive and an explicit empty whitelist stays closed") {
        Catalog catalog;
        catalog.maps.save("floor", 8, body);
        const auto view = catalog.maps.application("floor");
        REQUIRE(view.active);
        REQUIRE(view.state == ApplicationState::Active);
        const auto* stored = catalog.maps.document(view.active->id);
        REQUIRE(stored);
        CHECK(*stored == body);
        const auto* stations = catalog.maps.stations(view.active->id);
        REQUIRE(stations);
        const auto& ids = stations->at("dock").approaches.at("C").allowed_robot_ids;
        REQUIRE(ids);
        CHECK(ids->empty());
        return;
    }
    SECTION("a local rule cannot increase the maximum") { rules["approaches"]["C"]["maxLoadMassKg"] = 601; }
    SECTION("each approach belongs to this station") { rules["approaches"]["B"] = nlohmann::json::object(); }
    SECTION("null does not mean inherit") { rules["approaches"]["C"]["maxLoadMassKg"] = nullptr; }
    SECTION("future station requirements cannot be applied") { rules["version"] = 2; }
    const auto check = inspect_map({"floor", 8, 0}, body);
    REQUIRE_FALSE(check.check.errors.empty());
    REQUIRE_FALSE(check.candidate);
    Catalog catalog;
    catalog.maps.save("floor", 8, body);
    const auto result = map_application_json("floor", "second", catalog.maps.application("floor"));
    CHECK(result.at("activeVersion") == 7);
    CHECK(result.at("savedVersion") == 8);
    CHECK(result.at("validation").at("status") == "FAILED");
    const auto& issue = result.at("validation").at("issues").at(0);
    CHECK(issue.at("objectId") == "dock");
    CHECK(issue.at("objectType") == "STATION");
    if (rules.at("version") == 1) CHECK(issue.contains("approachId"));
    CHECK_FALSE(result.at("robotConfirmationSupported").get<bool>());
    CHECK(result.at("robots").empty());
}

TEST_CASE("An unfinished document can only be saved as a draft and cannot mask invalid rules") {
    auto body = editor_body();
    body["stations"] = nlohmann::json::parse(R"([{"id":"dock","u":11,"v":12}])");
    const auto draft = inspect_map({"draft", 1, 0}, body);
    CHECK(draft.check.errors.empty());
    CHECK_FALSE(draft.check.warnings.empty());
    CHECK_FALSE(draft.candidate);
    Catalog catalog;
    catalog.maps.save("draft", 1, body);
    CHECK(catalog.maps.application("draft").state == ApplicationState::Draft);
    CHECK_FALSE(catalog.maps.network("draft", 1));
    body["waypoints"][0]["compassNode"] = {{"version", 99}};
    CHECK_FALSE(inspect_map({"draft", 2, 0}, body).check.errors.empty());
}

TEST_CASE("Physical passages and zone limits come from the active directed network") {
    Catalog catalog;
    auto body = editor_body();
    body["edges"].push_back({{"id","ba"}, {"from","B"}, {"to","A"}, {"maxSpeed",0.2}});
    body["zones"] = nlohmann::json::parse(R"([{"id":"slow","type":"SPEED_LIMIT","maximumSpeed":0.4,
        "vertices":[{"u":3,"v":13},{"u":4,"v":13},{"u":4,"v":15},{"u":3,"v":15}]}])");
    catalog.maps.save("floor", 8, body);
    const auto result = map_application_json("floor", "second", catalog.maps.application("floor"));
    const auto& network = result.at("network");
    REQUIRE(network.at("version") == 8);
    CHECK(network.at("passages").size() == 2);
    const auto& ab = network.at("edges").at(0);
    const auto& ba = network.at("edges").at(1);
    CHECK(ab.at("passageIndex") == ba.at("passageIndex"));
    CHECK(ab.at("forward") != ba.at("forward"));
    CHECK(ab.at("staticLimitMps") == 0.4);
    CHECK(ab.at("limitingZoneIds").at(0) == "slow");
    CHECK(ba.at("staticLimitMps") == 0.2);
    CHECK(ba.at("limitingZoneIds").empty());
}

TEST_CASE("A manual section or inconsistent passage cannot be downgraded to a connectivity warning") {
    auto body = editor_body();
    SECTION("unknown format") { body["trafficSections"] = nlohmann::json::array({1}); }
    SECTION("different endpoints") {
        for (auto& edge : body["edges"]) edge["passageId"] = "shared";
    }
    const auto inspected = inspect_map({"floor", 8, 0}, body);
    REQUIRE_FALSE(inspected.check.errors.empty());
    CHECK_FALSE(inspected.candidate);
    REQUIRE_FALSE(inspected.check.issues.empty());
    if (!body.contains("trafficSections")) {
        const auto& error = inspected.check.issues.front();
        CHECK(error.code == "INCOMPATIBLE_PASSAGE");
        CHECK(error.object_type == "EDGE");
        CHECK(error.field == "passageId");
    }
}

} // namespace
} // namespace fleet_control::planning::maps_test
