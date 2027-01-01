#include "AssignmentFixture.hpp"

#include <algorithm>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace {

void place_south(MapPlanningContext& map) {
    place(map, "R7", "S");
    auto south = map.observation("R7")->state;
    ++south.stamp.header_id;
    south.robot.motion.geometry->heading_rad = std::numbers::pi / 2.;
    publish(map, std::move(south));
}

snapshots::ConfirmedMove start_to_b(MapPlanningContext& map) {
    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    publish(map, std::move(sample.state));
    map.record_move(move).value();
    return move;
}

MapPlanningContext& bound_to_c(PlanningRegistry& registry) {
    auto& map = queued(registry);
    map.set_queue({{request("M", "C", "R6")}, {}});
    bind_selected(map);
    return map;
}

TEST_CASE("A bound station keeps the selected approach and a moving forecast window") {
    PlanningRegistry registry;
    auto graph = roads();
    graph.stations = {{"bay", traffic::StationKind::Loading, {6, 2}, {"B", "C"}}};
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    auto job = request("M", "bay");
    job.priority = mission::MissionPriority::High;
    job.requirements.steps.front().arrivals = {{"B", {}}, {"C", {}}};
    job.requirements.steps.front().arrivals.front().station.allowed_robot_ids = std::vector<std::string>{"R7"};
    map.set_queue({{job}, {}});
    bind_selected(map);
    CHECK_FALSE(map.movement_review());
    auto settings = fixture::context;
    settings.clock.elapsed += 200ms;
    const auto work = map.begin(settings).value();
    REQUIRE(work->inputs.traffic.movements.size() == 1);
    const auto& move = work->inputs.traffic.movements.front();
    CHECK(move.request_id == "M");
    CHECK(move.goal_id == "bay");
    CHECK(move.arrival_node_id == "C");
    CHECK(move.priority == traffic::MissionPriority::High);
    REQUIRE(move.timing);
    CHECK(move.timing->waiting_allowance == policy.waiting_allowance);
    CHECK(move.timing->idle_surroundings.has_value());
    CHECK(move.timing->idle_position_tolerance_m == settings.idle_tolerance_m);
    map.finish(work->assess({256}), settings.clock.elapsed).value();
    const auto report = map.movement_review();
    REQUIRE(report);
    CHECK(report->result().source == work->id());
    CHECK(report->holds.empty());
    REQUIRE(report->result().proposals.size() == 1);
    CHECK(report->result().proposals.front().routes.at("R6").route.nodes.back() == "C");
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
    CHECK(map.state().commands.empty());
}

MapPlanningContext& crossing(PlanningRegistry& registry) {
    traffic::NetworkDefinition graph{
        .nodes = {{"W", {-4, 0}}, {"E", {4, 0}}, {"S", {0, -4}}, {"N", {0, 4}}},
        .edges = {{"we", "W", "E", {}, 1.}, {"sn", "S", "N", {}, 1.}}
    };
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    place(map, "R6", "W");
    place_south(map);
    auto urgent = request("second", "N", "R7");
    urgent.priority = mission::MissionPriority::High;
    map.set_queue({{request("first", "E", "R6"), urgent}, {}});
    bind_selected(map, 2);
    return map;
}

TEST_CASE("PBS can schedule both crossing paths but Control prepares only the compatible first base") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = crossing(registry);
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    REQUIRE(offers->commands.size() == 1);
    CHECK(offers->commands.contains("R7"));
    const auto status = map.movement_status();
    REQUIRE(status.routes.size() == 2);
    for (const auto& route : status.routes) {
        CHECK(route.edges.empty());
        CHECK(route.planned_edges.size() == 1);
    }
    CHECK(map.command_offers() == offers);
    CHECK(map.state().commands.empty());
}

TEST_CASE("Two independently assigned crossings receive a single compatible schedule without a grant") {
    PlanningRegistry registry;
    auto& map = crossing(registry);
    const auto work = review(map);
    CHECK(work->inputs.traffic.movements.size() == 2);
    const auto report = map.movement_review();
    REQUIRE(report);
    REQUIRE(report->result().proposals.size() == 1);
    const auto& group = report->result().proposals.front();
    REQUIRE_FALSE(group.failure);
    REQUIRE(group.routes.size() == 2);
    const auto& first = group.routes.at("R7").route.schedule.value();
    const auto& second = group.routes.at("R6").route.schedule.value();
    CHECK(first.waiting == 0ms);
    CHECK(second.waiting > 0ms);
    CHECK_FALSE(first.reservations.at(1).interval->overlaps(*second.reservations.at(1).interval));
    for (const auto& [id, record] : map.state().reservations.robots) {
        CHECK(record.occupancy.has_value());
        CHECK(record.committed.empty());
        CHECK_FALSE(record.route);
    }
}

TEST_CASE("An issued prefix is immutable and the continuation precedes a new start") {
    PlanningRegistry registry;
    auto graph = roads();
    graph.nodes.push_back({"D", {0, 8}});
    graph.nodes.push_back({"E", {4, 8}});
    graph.edges.push_back({"de", "D", "E", {}, 1.});
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    place(map, "R5", "D");
    map.set_queue({{request("new", "E", "R5"), request("M", "C", "R6")}, {}});
    bind_selected(map, 2);
    start_to_b(map);
    map.set_access("R6", {mission::Availability::Busy, "EXECUTING", {}}).value();
    const auto work = review(map);
    const auto& snapshot = work->inputs.traffic;
    REQUIRE(snapshot.movements.size() == 2);
    CHECK(snapshot.movements.front().robot_id == "R6");
    CHECK_FALSE(snapshot.movements.front().timing->idle_surroundings);
    CHECK(snapshot.movements.back().robot_id == "R5");
    REQUIRE(snapshot.executions.size() == 1);
    CHECK(snapshot.executions.front().base_end == 1);
    const auto report = map.movement_review();
    REQUIRE(report);
    const auto& groups = report->result().proposals;
    const auto group = std::ranges::find_if(groups, [](const auto& item) { return item.routes.contains("R6"); });
    REQUIRE(group != groups.end());
    const auto& suffix = group->routes.at("R6").route;
    CHECK(suffix.schedule->start_visit == 1);
    CHECK(suffix.edges == std::vector<std::string>{"bc"});
    const auto& protected_path = map.state().reservations.robots.at("R6").route.value();
    CHECK(protected_path.base_end == 1);
    CHECK(protected_path.edges == std::vector<std::string>{"ab"});
}

TEST_CASE("Replanning from the end of base allows a long remaining trip") {
    PlanningRegistry registry{release_to_b};
    auto graph = roads();
    graph.nodes.at(2).position.x = 84.;
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    map.set_queue({{request("M", "C", "R6")}, {}});
    bind_selected(map);
    start_to_b(map);
    const auto work = review(map);
    REQUIRE(work->inputs.traffic.movements.size() == 1);
    const auto report = map.movement_review();
    REQUIRE(report);
    const auto& suffix = report->result().proposals.at(0).routes.at("R6").route;
    REQUIRE(suffix.schedule);
    CHECK(suffix.schedule->start_visit == 1);
    CHECK(suffix.travel_time == 80s);
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
}

TEST_CASE("A pending command protects the possible path and suppresses a second request") {
    PlanningRegistry registry;
    auto& map = bound_to_c(registry);
    auto move = start_to_b(map);
    move.issued.edges.push_back("bc");
    SECTION("a known extension identifier") { move.issued.pending_extension = traffic::PendingExtension{"cmd", 2}; }
    SECTION("an outstanding command without an identifier") { move.issued.command_pending = true; }
    map.record_move(move).value();
    const auto work = review(map);
    CHECK(work->inputs.traffic.movements.empty());
    REQUIRE(work->inputs.traffic.executions.size() == 1);
    CHECK(map.movement_review()->holds.at("R6") == movement::Hold::PendingCommand);
    const auto& record = map.state().reservations.robots.at("R6");
    REQUIRE(record.route);
    REQUIRE(record.route->pending);
    CHECK(record.route->base_end == 1);
    CHECK(record.route->pending->end_visit == 2);
    CHECK(record.route->edges == std::vector<std::string>{"ab", "bc"});
    CHECK(std::ranges::any_of(record.committed, [](const auto& claim) {
        return claim.space.visit == 2 && claim.pending_command.has_value();
    }));
}

TEST_CASE("A possible extension blocks a different robot crossing its path until a confirmed rejection") {
    PlanningRegistry registry;
    auto graph = roads();
    graph.nodes.push_back({"S", {6, -4}});
    graph.nodes.push_back({"N", {6, 4}});
    graph.edges.push_back({"sn", "S", "N", {}, 1.});
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    place_south(map);
    map.set_queue({{request("M", "C", "R6"), request("cross", "N", "R7")}, {}});
    bind_selected(map, 2);
    auto move = start_to_b(map);
    move.issued.edges.push_back("bc");
    move.issued.pending_extension = traffic::PendingExtension{"cmd", 2};
    map.record_move(move).value();
    const auto pending = review(map);
    REQUIRE(pending->inputs.traffic.movements.size() == 1);
    CHECK(pending->inputs.traffic.movements.front().robot_id == "R7");
    const auto report = map.movement_review();
    REQUIRE(report);
    const auto& groups = report->result().proposals;
    REQUIRE_FALSE(groups.empty());
    CHECK(std::ranges::none_of(groups, [](const auto& group) { return group.routes.contains("R7"); }));
    move.issued.pending_extension.reset();
    fails_with(map.record_move(move), MapFailure::WrongExecution);
    move.issued.rejected_extension_id = "cmd";
    map.record_move(move).value();
    REQUIRE(review(map)->inputs.traffic.movements.size() == 2);
    CHECK_FALSE(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
    CHECK(std::ranges::any_of(map.movement_review()->result().proposals, [](const auto& group) {
        return group.routes.contains("R7");
    }));
}

TEST_CASE("An unassigned robot at the target invalidates a previous schedule and blocks a new one") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    bind_selected(map);
    review(map);
    REQUIRE(map.movement_review()->result().proposals.at(0).routes.contains("R6"));
    const auto old = map.begin(fixture::context).value();
    auto reply = old->assess({256});
    place(map, "R7", "B");
    fails_with(map.finish(std::move(reply), 2s), MapFailure::OutdatedResult);
    CHECK_FALSE(map.movement_review());
    const auto work = review(map);
    REQUIRE(work->inputs.traffic.robots.size() == 2);
    REQUIRE(work->inputs.traffic.movements.size() == 1);
    const auto report = map.movement_review();
    REQUIRE(report);
    const auto& groups = report->result().proposals;
    REQUIRE_FALSE(groups.empty());
    CHECK(std::ranges::none_of(groups, [](const auto& group) { return group.routes.contains("R6"); }));
    CHECK(map.state().reservations.robots.at("R7").occupancy->confirmed);
    CHECK(map.binding("R6"));
}

TEST_CASE("The owner keeps a binding and occupancy while a start is unavailable") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    bind_selected(map);
    auto settings = fixture::context;
    auto reason = movement::Hold::Unavailable;
    SECTION("lost access") { map.set_access("R6", {mission::Availability::Unavailable, "LOCKED", {}}).value(); }
    SECTION("expired State") {
        settings.clock.elapsed += 401ms;
        reason = movement::Hold::StaleState;
    }
    SECTION("interrupted") {
        auto state = fixture::reading(11);
        state.facts.interrupted = true;
        publish(map, state);
    }
    SECTION("the load is changing") {
        const auto loaded = robot::prepare_robot(fixture::profile(), rt::loaded()).value();
        map.begin_load_change("R6", {"pick", *loaded.motion.geometry->loads, 0.5}).value();
        reason = movement::Hold::PendingLoad;
    }
    SECTION("already at the approach") {
        auto state = fixture::reading(11);
        state.facts.node_id = "B";
        state.facts.position.x = 4;
        publish(map, state);
        reason = movement::Hold::AtApproach;
    }
    const auto work = map.begin(settings).value();
    CHECK(work->inputs.traffic.movements.empty());
    REQUIRE(work->inputs.traffic.robots.size() == 1);
    CHECK(work->holds.at("R6") == reason);
    CHECK(map.binding("R6"));
}

TEST_CASE("Reaching a bound target in the issued base requires no new route") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    bind_selected(map);
    start_to_b(map);
    CHECK(review(map)->inputs.traffic.movements.empty());
    CHECK(map.movement_review()->holds.at("R6") == movement::Hold::CoveredByBase);
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
}

TEST_CASE("A new mission leaves a corridor forwards and can return from its dead end") {
    PlanningRegistry registry{release_to_b};
    auto graph = roads();
    graph.edges.push_back({"ba", "B", "A", {}, 1.});
    graph.edges.push_back({"cb", "C", "B", {}, 1.});
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    const auto move = start_to_b(map);
    review(map);
    auto stopped = fixture::reading(12);
    stopped.facts.order_id = move.issued.id.order_id;
    stopped.facts.order_update = move.order_update;
    stopped.facts.node_id = "B";
    stopped.facts.node_sequence = 2;
    stopped.facts.position.x = 4.;
    publish(map, stopped);
    map.confirm_stop(move.issued.id).value();
    review(map);
    map.set_access("R6", fixture::available()).value();
    map.set_queue({{request("return", "A")}, {}});
    bind_selected(map);
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    REQUIRE(work->admission);
    REQUIRE(work->inputs.traffic.movements.size() == 1);
    map.finish(work->assess({256}), 2s).value();
    REQUIRE(map.movement_review());
    const auto& plans = map.movement_review()->result().plans;
    REQUIRE(plans.size() == 1);
    CHECK(plans.front().decision == traffic::Decision::Start);
    const auto offers = map.command_offers();
    REQUIRE(offers);
    CHECK(offers->commands.at("R6")->next.edges == std::vector<std::string>{"bc", "cb", "ba"});
}

TEST_CASE("Retiring a stopped order cannot restart the same binding on the next review") {
    PlanningRegistry registry;
    auto& map = bound_to_c(registry);
    const auto move = start_to_b(map);
    review(map);
    auto stopped = fixture::reading(12);
    stopped.facts.order_id = move.issued.id.order_id;
    stopped.facts.order_update = move.order_update;
    publish(map, std::move(stopped));
    map.confirm_stop(move.issued.id).value();
    CHECK(review(map)->inputs.traffic.movements.empty());
    CHECK(review(map)->inputs.traffic.movements.empty());
    CHECK(map.movement_review()->holds.at("R6") == movement::Hold::Stopped);
    REQUIRE(map.binding("R6"));
    map.release_assignment("R6", map.binding("R6")->source).value();
    CHECK_FALSE(map.movement_review());
    CHECK_FALSE(map.binding("R6"));
}

TEST_CASE("A new environment revision does not silently inherit an old target") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    bind_selected(map);
    review(map);
    map.stage(prepare(revision)).value();
    CHECK_FALSE(map.movement_review());
    const auto replacement = map.begin_replacement(fixture::context).value();
    CHECK(replacement->inputs.traffic.movements.empty());
    map.finish(replacement->assess({256}), 2s).value();
    const auto work = review(map);
    CHECK(work->inputs.traffic.movements.empty());
    CHECK(map.movement_review()->holds.at("R6") == movement::Hold::EnvironmentChanged);
    REQUIRE(map.binding("R6"));
    CHECK(map.binding("R6")->source.environment == original);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
