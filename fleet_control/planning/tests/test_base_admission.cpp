#include "AssignmentFixture.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace {

constexpr traffic::BaseHorizon horizon{8., 4.};

traffic::NetworkDefinition road(double b = 3., double c = 6., double d = 9.) {
    return {.nodes = {{"A", {0, 0}}, {"B", {b, 0}}, {"C", {c, 0}}, {"D", {d, 0}}, {"E", {15, 0}}},
            .edges = {{"ab", "A", "B", {}, 1.}, {"bc", "B", "C", {}, 1.},
                      {"cd", "C", "D", {}, 1.}, {"de", "D", "E", {}, 1.}}};
}

MapPlanningContext& assigned(PlanningRegistry& registry, traffic::NetworkDefinition graph = road(),
                             std::string goal = "E") {
    registry.add(prepare(original, std::move(graph))).value();
    auto& map = *registry.find("floor");
    park(map);
    map.set_queue({{request("M", std::move(goal), "R6")}, {}});
    bind_selected(map);
    return map;
}

snapshots::ConfirmedMove follow(MapPlanningContext& map, std::size_t end, bool requested = false,
                               std::vector<std::string> edges = {"ab", "bc", "cd", "de"}) {
    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.edges = std::move(edges);
    move.issued.base_end = end;
    move.waiting_for_release = end == 0;
    if (end) sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    sample.state.facts.extension_requested = requested;
    publish(map, std::move(sample.state));
    map.record_move(move).value();
    return move;
}

snapshots::ConfirmedMove lead(MapPlanningContext& map, std::vector<std::string> edges) {
    snapshots::Observation sample{map.observation("R7")->state, 2, 1900ms};
    auto move = fixture::drive(sample);
    ++sample.state.stamp.header_id;
    move.issued.id.robot_id = "R7";
    move.issued.id.order_id = sample.state.facts.order_id = "L-s0";
    move.mission_id = sample.state.facts.mission_id = "L";
    move.issued.origin = move.confirmed_node = sample.state.facts.node_id;
    move.issued.edges = std::move(edges);
    move.issued.base_end = move.issued.edges.size();
    sample.state.facts.next_edge = snapshots::ReleasedEdge{move.issued.edges.front(), 1};
    publish(map, std::move(sample.state));
    map.record_move(move).value();
    return move;
}

std::shared_ptr<const movement::Review> consider(MapPlanningContext& map,
                                                 const snapshots::SnapshotContext& settings = fixture::context) {
    const auto work = map.begin(settings).value();
    map.finish(work->assess({256}), settings.clock.elapsed).value();
    REQUIRE(work->admission);
    CHECK(work->admission->review_mode == traffic::BaseReviewMode::Selective);
    CHECK(work->admission->horizon == horizon);
    const auto report = map.movement_review();
    REQUIRE(report);
    CHECK(report->result().source == work->id());
    return report;
}

const traffic::RobotPlan& plan_for(const movement::Review& report, const std::string& id) {
    const auto& plans = report.result().plans;
    const auto plan = std::ranges::find(plans, id, &traffic::RobotPlan::robot_id);
    REQUIRE(plan != plans.end());
    return *plan;
}

TEST_CASE("The configured base target limits the initial proposal without issuing it") {
    PlanningRegistry registry{horizon};
    auto& map = assigned(registry);
    const auto report = consider(map);
    const auto& plan = plan_for(*report, "R6");
    CHECK(plan.decision == traffic::Decision::Start);
    CHECK(plan.base_end == 3);
    CHECK(plan.distance_m == 9.);
    CHECK(plan.edges.size() == 4);
    const auto status = map.movement_status();
    REQUIRE(status.routes.size() == 1);
    CHECK(status.source == report->result().source);
    CHECK(status.routes.front().nodes == std::vector<std::string>{"A"});
    CHECK(status.routes.front().edges.empty());
    CHECK(status.routes.front().planned_edges == plan.edges);
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
    REQUIRE(map.state().last_feedback);
    REQUIRE(map.state().last_feedback->commands);
    CHECK(map.state().last_feedback->commands->at("R6").outcome == traffic::CommandOutcome::NotIssued);
    CHECK(map.state().commands.empty());
}

TEST_CASE("Control lets the core evaluate each independent extension trigger") {
    PlanningRegistry registry{horizon};
    auto graph = road(2., 7., 9.);
    std::size_t end = 2;
    bool request = false;
    bool threshold = false;
    bool ahead = false;
    bool last = false;
    SECTION("sufficient distance and another node before the boundary") {}
    SECTION("the next confirmed node would already be inside the threshold") {
        graph = road();
        ahead = true;
    }
    SECTION("threshold reached exactly with one more intermediate node") {
        graph = road(2., 4., 8.);
        threshold = true;
    }
    SECTION("newBaseRequest above the threshold") { request = true; }
    SECTION("no guaranteed State before the end of one long edge") {
        graph = road(6., 9., 12.);
        end = 1;
        last = true;
    }
    auto& map = assigned(registry, std::move(graph));
    follow(map, end, request);
    const auto report = consider(map);
    const auto& signal = report->result().motion.at(0).base_review;
    REQUIRE(signal);
    CHECK(signal->requested == request);
    CHECK(signal->threshold_reached == threshold);
    CHECK(signal->threshold_ahead == ahead);
    CHECK(signal->last_chance() == last);
    const auto& plan = plan_for(*report, "R6");
    const bool due = threshold || ahead || request || last;
    CHECK(plan.decision == (due ? traffic::Decision::Extend : traffic::Decision::Keep));
    CHECK(plan.previous_end == end);
    CHECK(plan.base_end == (due ? end + 1 : end));
    CHECK(plan.required.size() == (due ? 2 : 0));
    CHECK(map.state().reservations.robots.at("R6").route->base_end == end);
    CHECK(map.state().commands.empty());
}

TEST_CASE("An identical confirmed route and refreshed State do not wake the owner again") {
    PlanningRegistry registry{horizon};
    auto& map = assigned(registry);
    const auto move = follow(map, 2);
    const auto first = consider(map);
    const auto revision = map.input_revision();
    auto sample = map.observation("R6")->state;
    ++sample.stamp.header_id;
    REQUIRE(publish(map, sample) == snapshots::Change::Refreshed);
    map.record_move(move).value();
    CHECK(map.input_revision() == revision);
    CHECK_FALSE(map.needs_review());
    CHECK(map.movement_review() == first);
    ++sample.stamp.header_id;
    sample.facts.extension_requested = true;
    REQUIRE(publish(map, sample) == snapshots::Change::Updated);
    REQUIRE(map.needs_review());
    const auto next = consider(map);
    CHECK(plan_for(*next, "R6").decision == traffic::Decision::Extend);
    CHECK(map.state().requested_base_ends.at("R6") == 2);
    CHECK(publish(map, sample) == snapshots::Change::Duplicate);
    CHECK_FALSE(map.needs_review());
}

TEST_CASE("An extension request on one road leaves the assignment on a separate road alone") {
    PlanningRegistry registry{horizon};
    auto graph = road(2., 7., 9.);
    graph.nodes.insert(graph.nodes.end(), {{"W", {0, 8}}, {"X", {2, 8}}, {"Y", {7, 8}}, {"Z", {9, 8}}});
    graph.edges.insert(graph.edges.end(), {{"wx", "W", "X", {}, 1.}, {"xy", "X", "Y", {}, 1.},
                                           {"yz", "Y", "Z", {}, 1.}});
    registry.add(prepare(original, std::move(graph))).value();
    auto& map = *registry.find("floor");
    park(map);
    place(map, "R7", "W");
    map.set_queue({{request("M", "E", "R6"), request("L", "Z", "R7")}, {}});
    bind_selected(map, 2);
    follow(map, 2);
    lead(map, {"wx", "xy"});
    const auto first = consider(map);
    REQUIRE(first->result().base_checks.size() == 2);
    REQUIRE(plan_for(*first, "R7").required.empty());

    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    state.facts.extension_requested = true;
    REQUIRE(publish(map, std::move(state)) == snapshots::Change::Updated);
    const auto next = consider(map);
    CHECK(next->result().base_checks.size() == 1);
    CHECK(next->result().base_checks.contains("R6"));
    CHECK(plan_for(*next, "R6").decision == traffic::Decision::Extend);
    CHECK(plan_for(*next, "R7").required.empty());
    CHECK(map.state().reservations.robots.at("R7").route->base_end == 2);
}

TEST_CASE("Renewal waits for a confirmed clearance and needs no new follower State") {
    PlanningRegistry registry{horizon};
    auto& map = assigned(registry, road(4., 8., 12.), "B");
    follow(map, 0, true, {"ab"});
    place(map, "R7", "B");
    auto ahead = lead(map, {"bc"});
    auto later = fixture::context;
    later.state_timeout = 10s;
    const auto waiting = consider(map, later);
    CHECK(plan_for(*waiting, "R6").required.empty());
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 0);
    CHECK(map.state().requested_base_ends.at("R6") == 0);
    const auto stopped = map.movement_status();
    REQUIRE(stopped.routes.size() == 1);
    CHECK(stopped.routes.front().edges.empty());
    CHECK(stopped.routes.front().planned_edges == std::vector<std::string>{"ab"});
    REQUIRE_FALSE(stopped.blocked.empty());
    CHECK(stopped.blocked.front().robot == "R6");
    CHECK(stopped.blocked.front().owner == "R7");
    CHECK_FALSE(stopped.blocked.front().owner_idle);
    const auto first_wait = map.traffic_frame().journeys.at("R6").history.wait;
    REQUIRE(first_wait);
    const auto sequence = map.observation("R6")->sequence;
    later.clock.elapsed += 4s;
    later.clock.wall += 4s;
    const auto unchanged = consider(map, later);
    CHECK(plan_for(*unchanged, "R6").required.empty());
    const auto still_waiting = map.traffic_frame().journeys.at("R6").history.wait;
    REQUIRE(still_waiting);
    CHECK(still_waiting->since == first_wait->since);
    CHECK(still_waiting->reason_since == first_wait->reason_since);

    auto state = map.observation("R7")->state;
    ++state.stamp.header_id;
    state.stamp.received_at += 4s;
    state.facts.next_edge.reset();
    state.facts.node_sequence = 2;
    state.facts.node_id = ahead.confirmed_node = "C";
    state.facts.position.x = 8.;
    ahead.confirmed_visit = 1;
    map.observe(std::move(state), later.clock, later.state_timeout).value();
    map.record_move(ahead).value();
    const auto report = consider(map, later);
    CHECK(map.observation("R6")->sequence == sequence);
    CHECK(report->result().base_checks.contains("R6"));
    CHECK(plan_for(*report, "R6").decision == traffic::Decision::Extend);
    CHECK(plan_for(*report, "R6").base_end == 1);
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 0);
}

TEST_CASE("A committed oncoming robot keeps the single lane protected") {
    PlanningRegistry registry{horizon};
    auto graph = road(4., 8., 12.);
    graph.edges.push_back({"cb", "C", "B", {}, 1.});
    auto& map = assigned(registry, std::move(graph), "C");
    place(map, "R7", "C");
    const auto oncoming = lead(map, {"cb"});
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    REQUIRE(work->inputs.traffic.executions.size() == 1);
    CHECK(work->inputs.traffic.executions.front().extension_access == traffic::ExtensionAccess::ProtectOnly);
    map.finish(work->assess({256}), 2s).value();
    const auto& protected_route = map.state().reservations.robots.at("R7").route;
    REQUIRE(protected_route);
    CHECK(protected_route->execution == oncoming.issued.id);
    CHECK(protected_route->base_end == 1);
    CHECK_FALSE(map.command_offers());
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
}

TEST_CASE("An idle robot at the end of a dead end blocks entry and stays unassigned") {
    PlanningRegistry registry{horizon};
    auto graph = road();
    graph.nodes.resize(2);
    graph.edges.resize(1);
    auto& map = assigned(registry, std::move(graph), "B");
    place(map, "R7", "B");
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    REQUIRE(work->inputs.traffic.movements.size() == 1);
    REQUIRE(work->inputs.traffic.robots.size() == 2);
    map.finish(work->assess({256}), 2s).value();
    CHECK_FALSE(map.command_offers());
    CHECK_FALSE(map.binding("R7"));
    CHECK(map.state().reservations.robots.at("R7").occupancy->confirmed);
    CHECK(map.movement_status().routes.empty());
}

TEST_CASE("A release request at a confirmed stop cannot override an unavailable robot") {
    PlanningRegistry registry{horizon};
    auto& map = assigned(registry);
    follow(map, 0, true);
    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    SECTION("operator excluded the robot") {
        map.set_access("R6", {mission::Availability::Unavailable, "EXCLUDED", {}}).value();
    }
    SECTION("interruption") { state.facts.interrupted = true; }
    SECTION("operation in progress") { state.facts.operating = true; }
    SECTION("charging") { state.facts.charging = true; }
    publish(map, std::move(state));
    const auto report = consider(map);
    CHECK(report->holds.at("R6") == movement::Hold::Unavailable);
    CHECK(plan_for(*report, "R6").required.empty());
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 0);
}

TEST_CASE("Existing rights remain protected when there is no eligible continuation") {
    PlanningRegistry registry{horizon};
    registry.add(prepare(original, road())).value();
    auto& map = *registry.find("floor");
    park(map);
    bool pending = false;
    SECTION("only an execution was recovered") { follow(map, 1, true); }
    SECTION("the target is already reached by the issued prefix") {
        map.set_queue({{request("M", "B", "R6")}, {}});
        bind_selected(map);
        follow(map, 1, true);
    }
    SECTION("an outstanding extension could still be accepted") {
        map.set_queue({{request("M", "E", "R6")}, {}});
        bind_selected(map);
        auto move = follow(map, 1, true);
        pending = true;
        move.issued.pending_extension = traffic::PendingExtension{"unknown", 2};
        map.record_move(move).value();
    }
    const auto report = consider(map);
    CHECK(plan_for(*report, "R6").required.empty());
    CHECK(plan_for(*report, "R6").base_end == 1);
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK(route->base_end == 1);
    CHECK(route->pending.has_value() == pending);
    if (pending) {
        REQUIRE(route->pending);
        CHECK(route->pending->end_visit == 2);
    }
}

TEST_CASE("A new obstacle only invalidates the dependent grant during admission validation") {
    PlanningRegistry registry{horizon};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    const auto prior = map.state();
    const auto work = map.begin(fixture::context).value();
    auto reply = work->assess({256});
    place(map, "R8", "B");
    fails_with(map.finish(std::move(reply), 2s), MapFailure::OutdatedResult);
    const auto check = map.begin_validation(fixture::context).value();
    REQUIRE(check->admission == work->admission);
    map.finish(check->assess({256}), 2s).value();
    const auto checked = map.validated_movements();
    REQUIRE(checked);
    CHECK(checked->deferred.contains("R6"));
    REQUIRE(checked->grants.size() == 1);
    CHECK(checked->grants.front().robot_id == "R7");
    CHECK(checked->grants.front().decision == traffic::Decision::Start);
    CHECK(map.state() == prior);
    CHECK(map.needs_review());
}

TEST_CASE("Map replacement remains forecast only even after an interrupted assignment") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto work = map.begin_assignment(fixture::context, policy).value();
    CHECK(map.abandon_assignment(work));
    map.stage(prepare(revision)).value();
    const auto replacement = map.begin_replacement(fixture::context).value();
    CHECK_FALSE(replacement->admission);
    map.finish(replacement->assess({256}), 2s).value();
    REQUIRE(map.movement_review());
    CHECK(map.movement_review()->result().plans.empty());
    CHECK_FALSE(map.state().base_dependencies);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
