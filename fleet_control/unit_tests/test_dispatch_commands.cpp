#include "fleet/DispatchCommands.hpp"
#include "planning/tests/AssignmentFixture.hpp"

#include <array>
#include <utility>

namespace fleet_control::planning::assignment_test {
namespace {

namespace wire = fms::dispatch::v1;
using dispatch::Issue;
using dispatch::PreparedRequest;

MapPlanningContext& to_c(PlanningRegistry& registry, bool detour = false) {
    auto network = roads();
    if (detour) {
        network.nodes.push_back({"D", {4, 4}});
        network.edges.push_back({"bd", "B", "D", {}, 1.});
        network.edges.push_back({"dc", "D", "C", {{8, 4}}, .6});
    }
    registry.add(prepare(original, std::move(network))).value();
    auto& map = *registry.find("floor");
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    bind_selected(map);
    return map;
}

std::shared_ptr<const dispatch::Offers> calculate(MapPlanningContext& map) {
    auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    auto offers = map.command_offers();
    REQUIRE(offers);
    REQUIRE(offers->commands.contains("R6"));
    return offers;
}

dispatch::Ticket install(MapPlanningContext& map, const dispatch::Offers& offers) {
    const std::array selected{dispatch::Selection{"R6", "send-M-1"}};
    return map.install_commands(offers, selected, 2s).value().front();
}

// Заказ уже идёт. В Dispatch ревизия шага равна 7, в State orderUpdateId равен 3.
wire::GetMissionResponse running(MapPlanningContext& map, bool at_boundary = false) {
    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.edges = {"ab", "bc"};
    move.issued.issued_speed_limits_mps = {.75};
    auto& facts = sample.state.facts;
    if (at_boundary) {
        move.confirmed_visit = 1;
        move.confirmed_node = facts.node_id = "B";
        facts.node_sequence = 2;
        facts.position.x = 4.;
        move.waiting_for_release = true;
        move.issued.surroundings->first_blocked_edge = 1;
    } else {
        facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
        facts.driving = true;
    }
    publish(map, sample.state);
    map.record_move(move).value();

    wire::GetMissionResponse response;
    response.set_instance_id("dispatch-1");
    response.set_add_attempt(0);
    auto* mission = response.mutable_mission();
    mission->set_mission_id("M");
    mission->set_robot_id("R6");
    auto* step = mission->add_nodes();
    step->set_id("s0");
    auto* route = step->mutable_move();
    route->set_released_nodes(2);
    for (const auto* id : {"A", "B", "C"}) {
        auto* point = route->add_nodes();
        point->set_node_id(id);
        point->set_map_id("floor");
        point->set_x(map.environment().network().nodes.at(id).point.position.x);
    }
    route->add_edges()->set_edge_id("ab");
    route->mutable_edges(0)->set_maximum_speed(.75);
    route->add_edges()->set_edge_id("bc");
    route->mutable_edges(1)->set_maximum_speed(1.);
    auto* status = response.mutable_status();
    status->set_robot_id("R6");
    status->set_mission_id("M");
    status->set_state(fms::v1::MISSION_STATE_RUNNING);
    status->set_current_node_id("s0");
    auto* active = status->add_steps();
    active->set_node_id("s0");
    active->set_state(fms::v1::STEP_STATE_RUNNING);
    active->set_attempts(1);
    auto* progress = active->mutable_move();
    progress->set_revision(7);
    progress->set_confirmed_revision(7);
    progress->set_last_node_index(move.confirmed_visit);
    progress->set_last_node_id(move.confirmed_node);
    progress->set_waiting_for_release(at_boundary);
    progress->set_released_nodes(2);
    progress->set_total_nodes(3);
    return response;
}

TEST_CASE("AddMission carries a speed-limited horizon without releasing it") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = to_c(registry);
    const auto offers = calculate(map);
    const auto prepared = PreparedRequest::start(*offers, "R6").value();
    fails_with(prepared.take(map, {}, 2s), MapFailure::InvalidCommand);
    auto ticket = install(map, *offers);
    auto sent = prepared.take(map, ticket, 2s).value();
    const auto& job = std::get<wire::AddMissionRequest>(sent).mission();
    CHECK(job.robot_id() == "R6");
    CHECK(job.mission_id() == "M");
    REQUIRE(job.nodes_size() == 1);
    CHECK(job.nodes(0).id() == "s0");
    const auto& route = job.nodes(0).move();
    REQUIRE(route.nodes_size() == 3);
    REQUIRE(route.edges_size() == 2);
    CHECK(route.nodes(0).node_id() == "A");
    CHECK(route.nodes(2).node_id() == "C");
    CHECK(route.nodes(2).map_id() == "floor");
    CHECK(route.nodes(2).x() == 8.);
    CHECK(route.edges(0).maximum_speed() == 1.);
    CHECK(route.edges(1).maximum_speed() == 1.);
    CHECK(route.released_nodes() == 2);
    CHECK(map.state().reservations.robots.at("R6").route->edges == std::vector<std::string>{"ab"});
    fails_with(prepared.take(map, ticket, 2s), MapFailure::AlreadyHandedOff);
}

TEST_CASE("A required action needs its actual payload and stays on the destination") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = add(registry);
    park(map);
    auto job = request("M", "B");
    job.requirements.steps.front().required_actions.push_back({"pick", mission::ActionScope::Node, {"lhd"}});
    map.set_queue({{job}, {}});
    bind_selected(map);
    const auto offers = calculate(map);
    CHECK_FALSE(PreparedRequest::start(*offers, "R6"));
    wire::AddMissionRequest prototype;
    auto* step = prototype.mutable_mission()->add_nodes();
    step->set_id("s0");
    auto* goal = step->mutable_move()->add_nodes();
    goal->set_node_id("B");
    auto* action = goal->add_actions();
    action->set_action_type("pick");
    action->set_action_id("pick-1");
    action->set_blocking_type(fms::v1::BLOCKING_TYPE_HARD);
    CHECK_FALSE(PreparedRequest::start(*offers, "R6", prototype));
    auto* parameter = action->add_parameters();
    parameter->set_key("lhd");
    parameter->mutable_value()->set_string_value("front");
    const auto prepared = PreparedRequest::start(*offers, "R6", prototype).value();
    const auto sent = prepared.take(map, install(map, *offers), 2s).value();
    const auto& route = std::get<wire::AddMissionRequest>(sent).mission().nodes(0).move();
    CHECK(route.nodes(0).actions().empty());
    REQUIRE(route.nodes(1).actions_size() == 1);
    CHECK(route.nodes(1).actions(0).action_id() == "pick-1");
    CHECK(route.nodes(1).actions(0).parameters(0).value().string_value() == "front");
}

TEST_CASE("A later mission step retains its own route with only the origin released") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = add(registry);
    park(map);
    auto job = request("M", "B");
    job.requirements.steps.push_back({"C", {{"C", {}}}, {}, {}});
    map.set_queue({{job}, {}});
    bind_selected(map);
    const auto offers = calculate(map);
    CHECK_FALSE(PreparedRequest::start(*offers, "R6"));
    wire::AddMissionRequest prototype;
    prototype.set_attempt(2);
    auto* first = prototype.mutable_mission()->add_nodes();
    first->set_id("s0");
    first->mutable_move();
    auto* second = prototype.mutable_mission()->add_nodes();
    second->set_id("s1");
    auto* later = second->mutable_move();
    for (const auto* id : {"B", "C"}) {
        auto* point = later->add_nodes();
        point->set_node_id(id);
        point->set_map_id("floor");
        point->set_x(map.environment().network().nodes.at(id).point.position.x);
    }
    later->add_edges()->set_edge_id("bc");
    later->set_released_nodes(2);
    const auto prepared = PreparedRequest::start(*offers, "R6", prototype).value();
    const auto sent = prepared.take(map, install(map, *offers), 2s).value();
    const auto& add = std::get<wire::AddMissionRequest>(sent);
    REQUIRE(add.mission().nodes_size() == 2);
    CHECK(add.attempt() == 2);
    CHECK(add.mission().nodes(0).move().released_nodes() == 2);
    CHECK(add.mission().nodes(1).move().released_nodes() == 1);
    CHECK(add.mission().nodes(1).move().edges(0).edge_id() == "bc");
}

TEST_CASE("Start refuses a different robot, goal or unplanned action before protection changes") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = to_c(registry);
    const auto offers = calculate(map);
    wire::AddMissionRequest prototype;
    auto* step = prototype.mutable_mission()->add_nodes();
    step->set_id("s0");
    auto* destination = step->mutable_move()->add_nodes();
    destination->set_node_id("C");
    SECTION("wrong robot") { prototype.mutable_mission()->set_robot_id("R7"); }
    SECTION("wrong goal") { destination->set_node_id("B"); }
    SECTION("operation absent from the job") {
        auto* action = destination->add_actions();
        action->set_action_type("drop");
        action->set_blocking_type(fms::v1::BLOCKING_TYPE_HARD);
    }
    CHECK_FALSE(PreparedRequest::start(*offers, "R6", prototype));
    CHECK(map.state().commands.empty());
}

TEST_CASE("An ordinary extension in motion changes the released count without replacing the tail") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = to_c(registry);
    const auto current = running(map);
    auto offers = calculate(map);
    auto prepared = PreparedRequest::update(*offers, "R6", current, 0).value();
    const auto ticket = install(map, *offers);
    CHECK(ticket->command->order_update == 4);
    CHECK(ticket->command->next.issued_speed_limits_mps.at(0) == .75);
    auto sent = prepared.take(map, ticket, 2s).value();
    const auto& request = std::get<wire::ExtendMissionRequest>(sent);
    CHECK(request.mission_id() == "M");
    CHECK(request.move_node_id() == "s0");
    CHECK(request.revision() == 8);
    CHECK(request.released_nodes() == 3);
    CHECK_FALSE(request.has_replace_tail());
}

TEST_CASE("Only the scoped, confirmed Dispatch route can be extended") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = to_c(registry);
    auto current = running(map);
    auto offers = calculate(map);
    auto* route = current.mutable_mission()->mutable_nodes(0)->mutable_move();
    auto* step = current.mutable_status()->mutable_steps(0);
    auto expected = Issue::WrongExecution;
    SECTION("unscoped") { current.clear_add_attempt(); }
    SECTION("new session") { current.set_instance_id("restarted"); }
    SECTION("different AddMission") { current.set_add_attempt(1); }
    SECTION("step retried") { step->set_attempts(2); }
    SECTION("unconfirmed revision") { step->mutable_move()->set_confirmed_revision(6); }
    SECTION("pending publication") { current.set_unpublished_revision(8); }
    SECTION("changed prefix") { route->mutable_nodes(1)->set_x(4.5); expected = Issue::WrongRoute; }
    SECTION("changed horizon speed") {
        route->mutable_edges(1)->set_maximum_speed(1.25);
        expected = Issue::ChangedLimit;
    }
    auto prepared = PreparedRequest::update(*offers, "R6", current, 0);
    REQUIRE_FALSE(prepared);
    CHECK(prepared.error() == expected);
    CHECK(map.state().commands.empty());
}

TEST_CASE("The detour starts after B, keeps the issued A-B and reaches the original goal C") {
    PlanningRegistry registry{traffic::BaseHorizon{12., 4.}};
    auto& map = to_c(registry, true);
    const auto current = running(map, true);
    const auto offers = calculate(map);
    REQUIRE(offers->commands.at("R6")->decision == traffic::Decision::Reroute);
    const auto prepared = PreparedRequest::update(*offers, "R6", current, 0).value();
    const auto ticket = install(map, *offers);
    const auto sent = prepared.take(map, ticket, 2s).value();
    const auto& request = std::get<wire::ExtendMissionRequest>(sent);
    REQUIRE(request.has_replace_tail());
    const auto& tail = request.replace_tail();
    CHECK(tail.from_index() == 1);
    REQUIRE(tail.edges_size() == 2);
    REQUIRE(tail.nodes_size() == 2);
    CHECK(tail.edges(0).edge_id() == "bd");
    CHECK(tail.nodes(0).node_id() == "D");
    CHECK(tail.edges(1).edge_id() == "dc");
    CHECK(tail.nodes(1).node_id() == "C");
    REQUIRE(tail.edges(1).shape_size() == 1);
    CHECK(tail.edges(1).shape(0).y() == 4.);
    CHECK(tail.edges(1).maximum_speed() == .6);
    CHECK(ticket->command->next.edges == std::vector<std::string>{"ab", "bd", "dc"});
    CHECK(ticket->command->next.issued_speed_limits_mps.front() == .75);
    CHECK_FALSE(ticket->command->next.surroundings->first_blocked_edge);
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
