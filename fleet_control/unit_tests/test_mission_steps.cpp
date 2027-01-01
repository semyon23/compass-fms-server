#include "assignment/Requirements.hpp"
#include "fleet/CommandJournal.hpp"
#include "fleet/DispatchMission.hpp"
#include "fleet/ExecutionRecovery.hpp"
#include "fleet/RecoverySnapshot.hpp"
#include "planning/assignment/Itinerary.hpp"
#include "planning/tests/AssignmentFixture.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace {

namespace wire = fms::dispatch::v1;
namespace db = fms::database::v1;
namespace api = fms::v1;
using dispatch::PreparedRequest;

MapPlanningContext& three_legs(PlanningRegistry& registry) {
    auto graph = roads();
    graph.nodes.push_back({"D", {12, 0}});
    graph.edges.push_back({"cd", "C", "D", {}, 1.});
    registry.add(prepare(original, std::move(graph))).value();
    return *registry.find("floor");
}

std::shared_ptr<const dispatch::Offers> calculate_steps(MapPlanningContext& map,
                                                       snapshots::SnapshotContext settings = fixture::context) {
    const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    return map.command_offers();
}

nlohmann::json transfer(const std::string& type) {
    return {{"actionType", type}, {"actionParameters", nlohmann::json::array({
        {{"key", "loadId"}, {"value", "1"}}, {{"key", "lhd"}, {"value", "front"}},
        {{"key", "loadType"}, {"value", "EPAL"}}})}};
}

struct Journey {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    MapPlanningContext& map = three_legs(registry);
    Mission job;
    mission::MissionRequest request_data = request("M", "B");
    robot::RobotProfile profile = fixture::profile();
    snapshots::LiveState state = fixture::reading();
    std::vector<db::StoredControlCommand> rows;
    wire::GetMissionResponse live;
    wire::AddMissionRequest accepted;
    dispatch::Ticket ticket;

    explicit Journey(bool cargo = false, bool prior_stop = false) {
        job.id = "M";
        job.robot_id = "R6";
        job.map_id = "floor";
        job.state = "ASSIGNED";
        job.created_at_ms = 10000;
        job.steps = {{"B"}, {"C"}, {"D"}};
        if (cargo) {
            profile.actions = {{"pick", mission::ActionScope::Node, {"lhd", "loadId", "loadType"}},
                               {"drop", mission::ActionScope::Node, {"lhd", "loadId", "loadType"}}};
            job.steps[0].actions.push_back(transfer("pick"));
            job.steps[1].actions.push_back(transfer("drop"));
        }
        const std::vector<std::vector<std::string>> arrivals{{"B"}, {"C"}, {"D"}};
        request_data.requirements = requirements::read_steps(job, arrivals, {});
        state.robot = robot::prepare_robot(profile, rt::unloaded()).value();
        publish(map, state);
        map.set_access("R6", fixture::available()).value();
        if (prior_stop) CHECK_FALSE(calculate_steps(map));
        map.set_queue({{request_data}, {}});
        bind_selected(map);
    }

    dispatch::Request send(const dispatch::Offers& offers, PreparedRequest& prepared, const std::string& id) {
        const std::array selection{dispatch::Selection{"R6", id}};
        ticket = map.install_commands(offers, selection, 2s).value().front();
        *rows.emplace_back().mutable_command() = prepared.journal(ticket).value();
        return prepared.take(map, ticket, rows.back(), 2s).value();
    }

    void observe(int index, std::uint32_t attempt = 1) {
        const auto& item = live.mission().nodes(index);
        const auto& progress = live.status().steps(index).move();
        auto& facts = state.facts;
        facts.idle = false;
        facts.mission_id = "M";
        facts.node_id = progress.last_node_id();
        facts.position = map.environment().network().nodes.at(facts.node_id).point.position;
        facts.order_id = "M-" + item.id();
        if (attempt > 1) facts.order_id += "-a" + std::to_string(attempt);
        facts.node_sequence = 0;
        facts.order_update = attempt == 1 ? progress.revision() : 0;
        facts.extension_requested = progress.waiting_for_release();
        facts.next_edge.reset();
        if (progress.released_nodes() > 1)
            facts.next_edge = snapshots::ReleasedEdge{item.move().edges(0).edge_id(), 1};
        ++state.stamp.header_id;
        state.stamp.received_at = fixture::arrival.wall;
        publish(map, state);
    }

    void running(int index) {
        const auto& item = live.mission().nodes(index);
        auto* status = live.mutable_status();
        status->set_current_node_id(item.id());
        auto* step = status->mutable_steps(index);
        step->set_attempts(1);
        step->set_state(api::STEP_STATE_RUNNING);
        auto* progress = step->mutable_move();
        progress->set_last_node_id(item.move().nodes(0).node_id());
        progress->set_total_nodes(2);
        progress->set_released_nodes(item.move().released_nodes());
        progress->set_waiting_for_release(item.move().released_nodes() == 1);
    }

    void start(bool retry = false, snapshots::SnapshotContext settings = fixture::context) {
        const auto offers = calculate_steps(map, settings);
        REQUIRE(offers);
        auto prepared = dispatch::prepare_start(*offers, job, profile, rt::unloaded(), 7, {256}).value();
        if (retry) {
            // Отдельный вход Dispatch с явно разрешённым повтором первого шага.
            wire::AddMissionRequest prototype;
            prototype.set_attempt(7);
            for (int i = 0; i < 3; ++i) {
                auto* node = prototype.mutable_mission()->add_nodes();
                node->set_id("s" + std::to_string(i));
                auto* move = node->mutable_move();
                if (i == 0) {
                    node->set_on_failure(api::FAILURE_ACTION_RETRY);
                    node->set_max_retries(1);
                    continue;
                }
                for (int j = i - 1; j <= i; ++j) {
                    auto* point = move->add_nodes();
                    point->set_node_id(job.steps[j].node_id);
                    point->set_map_id("floor");
                    point->set_x(4. * (j + 1));
                }
                auto* road = move->add_edges();
                road->set_edge_id(i == 1 ? "bc" : "cd");
                road->set_maximum_speed(1.);
            }
            prepared = PreparedRequest::start(*offers, "R6", std::move(prototype)).value();
        }
        accepted = std::get<wire::AddMissionRequest>(send(*offers, prepared, "add"));
        *live.mutable_mission() = accepted.mission();
        live.set_add_attempt(7);
        live.set_instance_id("dispatch-1");
        auto* status = live.mutable_status();
        status->set_mission_id("M");
        status->set_robot_id("R6");
        status->set_state(api::MISSION_STATE_RUNNING);
        for (const auto& item : live.mission().nodes()) {
            auto* step = status->add_steps();
            step->set_node_id(item.id());
            step->set_state(api::STEP_STATE_PENDING);
        }
        running(0);
        observe(0);
        REQUIRE(prepared.reconcile(map, ticket, live, 2s).value() == dispatch::Handling::Accepted);
    }

    void advance(int index) {
        auto* step = live.mutable_status()->mutable_steps(index - 1);
        const auto& goal = live.mission().nodes(index - 1).move().nodes(1);
        step->set_state(api::STEP_STATE_COMPLETED);
        step->mutable_move()->set_last_node_id(goal.node_id());
        step->mutable_move()->set_last_node_index(1);
        for (const auto& expected : goal.actions()) {
            auto* action = step->add_actions();
            action->set_action_id(step->node_id() + "-done");
            action->set_node_id(goal.node_id());
            action->set_action_type(expected.action_type());
            action->set_status(api::ACTION_STATUS_FINISHED);
        }
        running(index);
        observe(index);
    }

    auto sync() { return dispatch::synchronize_step(map, live, rows, 2s, 500ms); }

    void extend(int index) {
        REQUIRE(sync());
        CHECK_FALSE(calculate_steps(map));
        REQUIRE(map.needs_review());
        const auto offers = calculate_steps(map);
        REQUIRE(offers);
        const auto& binding = *map.binding("R6");
        CHECK(binding.step.index == static_cast<std::size_t>(index));
        CHECK(binding.assignment.candidate.arrival_node_id == "B");
        CHECK(binding.destination()->arrival_node_id == job.steps[index].node_id);
        CHECK(map.movement_status().routes.at(0).step_index == index);
        auto prepared = PreparedRequest::update(*offers, "R6", live, 7).value();
        const auto id = "s" + std::to_string(index);
        const auto update = std::get<wire::ExtendMissionRequest>(send(*offers, prepared, "extend-" + id));
        CHECK(update.move_node_id() == id);
        CHECK(update.revision() == 1);
        CHECK(update.released_nodes() == 2);
        live.mutable_mission()->mutable_nodes(index)->mutable_move()->set_released_nodes(2);
        auto* progress = live.mutable_status()->mutable_steps(index)->mutable_move();
        progress->set_revision(1);
        progress->set_confirmed_revision(1);
        progress->set_released_nodes(2);
        progress->set_waiting_for_release(false);
        observe(index);
        REQUIRE(prepared.reconcile(map, ticket, live, 2s).value() == dispatch::Handling::Accepted);
    }
};

TEST_CASE("Visit zero of the next Order starts with the confirmed approach of the previous step") {
    Journey trip;
    trip.start();
    trip.advance(1);
    REQUIRE(trip.sync());
    const auto work = trip.map.begin(fixture::context).value();
    CHECK(work->inputs.traffic.robots.front().incoming_edge_id == "ab");
}

TEST_CASE("Each new Order keeps its start radius through extension and journal replay") {
    Journey trip;
    auto settings = fixture::context;
    settings.start_position_tolerance_m = .30;
    SECTION("new orders follow the map and the robot body") { settings.idle_tolerance_m.reset(); }
    SECTION("old orders preserve the recorded radius") { settings.idle_tolerance_m = .10; }
    trip.start(false, settings);
    for (const auto& step : trip.accepted.mission().nodes()) {
        const auto& route = step.move();
        REQUIRE(route.nodes_size() == 2);
        CHECK(route.nodes(0).allowed_deviation_xy() == .30);
        CHECK_FALSE(route.nodes(1).has_allowed_deviation_xy());
    }
    trip.advance(1);
    trip.extend(1);
    const auto history = dispatch::journal::replay(trip.map.environment(), trip.request_data, trip.rows);
    REQUIRE(history);
    CHECK(history->latest.issued.route.start_position_tolerance_m == .30);
    CHECK(history->latest.issued.route.position_tolerance_m == settings.idle_tolerance_m);
}

TEST_CASE("One Add and two independent revisions carry a mission from s0 through s2") {
    Journey trip;
    trip.start();
    REQUIRE(trip.accepted.mission().nodes_size() == 3);
    CHECK(trip.accepted.mission().nodes(1).move().released_nodes() == 1);
    CHECK(trip.accepted.mission().nodes(2).move().released_nodes() == 1);
    trip.advance(1);
    trip.extend(1);
    trip.advance(2);
    trip.extend(2);
    std::ranges::reverse(trip.rows);
    const auto history = dispatch::journal::replay(trip.map.environment(), trip.request_data, trip.rows).value();
    CHECK(history.binding.step.index == 2);
    CHECK(history.latest.issued.route.id.order_id == "M-s2");
    CHECK(history.latest.issued.order_update == 1);
    CHECK(history.command_ids.size() == 3);
    trip.rows.erase(trip.rows.begin() + 1);
    CHECK_FALSE(dispatch::journal::replay(trip.map.environment(), trip.request_data, trip.rows));
}

TEST_CASE("Only the scoped active order and a completed prefix permit a step change") {
    Journey trip;
    trip.start();
    trip.advance(1);
    SECTION("late Dispatch") { trip.live.set_instance_id("old"); }
    SECTION("another Add") { trip.live.set_add_attempt(6); }
    SECTION("previous step still running") { trip.live.mutable_status()->mutable_steps(0)->set_state(api::STEP_STATE_RUNNING); }
    SECTION("different arrival") { trip.live.mutable_status()->mutable_steps(0)->mutable_move()->set_last_node_id("C"); }
    SECTION("unexpected revision") { trip.live.mutable_status()->mutable_steps(0)->mutable_move()->set_revision(3); }
    SECTION("another order") {
        trip.state.facts.order_id = "M-s0";
        ++trip.state.stamp.header_id;
        publish(trip.map, trip.state);
    }
    SECTION("expired State") {
        CHECK_FALSE(dispatch::synchronize_step(trip.map, trip.live, trip.rows, 2501ms, 500ms));
        return;
    }
    CHECK_FALSE(trip.sync());
    CHECK(trip.map.binding("R6")->step.index == 0);
    CHECK(trip.map.state().reservations.robots.at("R6").route->execution.order_id == "M-s0");
}

TEST_CASE("A retry uses the new order and cannot resurrect the first attempt") {
    Journey trip;
    trip.start(true);
    auto* step = trip.live.mutable_status()->mutable_steps(0);
    step->set_attempts(2);
    CHECK_FALSE(trip.sync());
    trip.observe(0, 2);
    REQUIRE(trip.sync());
    CHECK(trip.map.binding("R6")->step.attempt == 2);
    CHECK_FALSE(calculate_steps(trip.map));
    CHECK(trip.map.state().reservations.robots.at("R6").route->execution.order_id == "M-s0-a2");
    step->set_attempts(1);
    CHECK_FALSE(trip.sync());
    step->set_attempts(3);
    trip.observe(0, 3);
    CHECK_FALSE(trip.sync());
}

TEST_CASE("Finished pick and drop require the matching inventory before the next extension") {
    Journey trip{true};
    trip.start();
    const auto& mission = trip.accepted.mission();
    CHECK(mission.nodes(1).move().edges(0).maximum_speed() == 0.5);
    CHECK(mission.nodes(2).move().edges(0).maximum_speed() == 1.);
    trip.advance(1);
    CHECK_FALSE(trip.sync());
    auto cargo = rt::loaded();
    cargo.loads->front().cargo.load_id = "other";
    trip.state.robot = robot::prepare_robot(trip.profile, cargo).value();
    trip.observe(1);
    CHECK_FALSE(trip.sync());
    trip.state.robot = robot::prepare_robot(trip.profile, rt::loaded()).value();
    trip.observe(1);
    auto* action = trip.live.mutable_status()->mutable_steps(0)->mutable_actions(0);
    action->set_status(api::ACTION_STATUS_RUNNING);
    CHECK_FALSE(trip.sync());
    action->set_status(api::ACTION_STATUS_FINISHED);
    trip.extend(1);
    trip.advance(2);
    CHECK_FALSE(trip.sync());
    trip.state.robot = robot::prepare_robot(trip.profile, rt::unloaded()).value();
    trip.observe(2);
    trip.extend(2);
}

TEST_CASE("An unconfirmed action or changed payload cannot enter the durable plan") {
    Journey trip{true};
    const auto offers = calculate_steps(trip.map);
    REQUIRE(offers);
    trip.job.steps[0].actions[0]["actionParameters"][0]["value"] = "other";
    CHECK_FALSE(dispatch::prepare_start(*offers, trip.job, trip.profile, rt::unloaded(), 7, {256}));
}

TEST_CASE("A restart between steps uses the active grant even before the first Extend on that step") {
    Journey trip;
    trip.start();
    trip.advance(1);
    SECTION("s1 has only the origin") {}
    SECTION("s2 has its own confirmed revision one") {
        trip.extend(1);
        trip.advance(2);
        trip.extend(2);
        std::ranges::reverse(trip.rows);
    }
    const auto index = trip.live.status().current_node_id() == "s1" ? 1 : 2;
    api::GetExecutionCheckpointResponse cp;
    cp.set_kind(api::GetExecutionCheckpointResponse::ACTIVE);
    cp.set_checkpoint_version(9);
    cp.set_accepted_add(trip.accepted.SerializeAsString());
    cp.set_mission_id("M");
    cp.set_robot_id("R6");
    cp.set_add_attempt(7);
    cp.set_grant_step(trip.live.status().current_node_id());
    cp.set_grant_order(trip.state.facts.order_id);
    cp.set_grant_update(trip.state.facts.order_update);
    *cp.mutable_executed_mission() = trip.live.mission();
    *cp.mutable_status() = trip.live.status();
    wire::GetRecoveryInventoryResponse inventory;
    inventory.set_state(wire::GetRecoveryInventoryResponse::READY);
    inventory.set_instance_id("dispatch-1");
    inventory.set_revision(2);
    inventory.mutable_live_restrictions();
    inventory.add_robots("R6");
    inventory.add_blocked_robots("R6");
    auto* entry = inventory.add_missions();
    entry->set_mission_id("M");
    entry->set_robot_id("R6");
    entry->set_add_attempt(7);
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& restored = three_legs(registry);
    const auto ticket = restored.interrupt("R6", "dispatch-1", 2s, recovery::Cause::Restart).value();
    const auto recover = [&] {
        return dispatch::recover_execution(ticket, {inventory, trip.rows}, trip.state, restored.environment(),
                                           trip.request_data, cp, &trip.live);
    };
    cp.set_grant_order("M-s0");
    CHECK_FALSE(recover());
    cp.set_grant_order(trip.state.facts.order_id);
    cp.mutable_status()->mutable_steps(0)->set_state(api::STEP_STATE_FAILED);
    CHECK_FALSE(recover());
    *cp.mutable_status() = trip.live.status();
    REQUIRE(recover());
    trip.job.step_states.resize(trip.job.steps.size());
    const dispatch::RecoveryInput input{trip.job, trip.request_data, {}};
    dispatch::ExecutionRead read{trip.rows, cp, trip.live, trip.job, {}};
    auto checked = dispatch::verify_execution(ticket, inventory, read, trip.state, restored.environment(), &input);
    REQUIRE(checked);
    REQUIRE(checked->status);
    CHECK(checked->status->current_node_id() == cp.grant_step());
    CHECK(checked->evidence.state.robot.motion.incoming_edge_id == (index == 1 ? "ab" : "bc"));
    restored.stage_recovery(ticket, std::move(checked->evidence), fixture::arrival, 500ms).value();
    CHECK_FALSE(calculate_steps(restored));
    REQUIRE(restored.binding("R6"));
    CHECK(restored.binding("R6")->step.index == static_cast<std::size_t>(index));
    CHECK(restored.state().reservations.robots.at("R6").route->execution.order_id == cp.grant_order());
    CHECK(restored.state().commands.at("R6").ids.size() == trip.rows.size());
}

TEST_CASE("A terminal status on the last accepted Extend still needs a stopped State at the destination") {
    Journey trip;
    trip.start();
    trip.advance(1);
    trip.extend(1);
    trip.advance(2);
    trip.extend(2);
    const dispatch::RobotReply done{dispatch::RobotReply::Result::Completed, 1, "D", false, 7};
    CHECK(trip.map.report_command(trip.ticket, done, 2s).value() == dispatch::Handling::AwaitingState);
    REQUIRE(trip.map.state().reservations.robots.at("R6").route);
    auto& facts = trip.state.facts;
    facts.idle = true;
    facts.mission_id.clear();
    facts.next_edge.reset();
    facts.node_id = "D";
    facts.node_sequence = 2;
    facts.position.x = 12.;
    ++trip.state.stamp.header_id;
    publish(trip.map, trip.state);
    CHECK_FALSE(calculate_steps(trip.map));
    CHECK_FALSE(trip.map.state().reservations.robots.at("R6").route);
    REQUIRE(trip.map.state().reservations.robots.at("R6").occupancy->confirmed);
    CHECK(trip.map.report_command(trip.ticket, done, 2s).value() == dispatch::Handling::Duplicate);
}

TEST_CASE("The legacy journal can only identify s0 on the first attempt") {
    Journey trip;
    trip.start();
    auto* row = trip.rows.front().mutable_command();
    auto json = nlohmann::json::parse(row->recovery_json());
    json["schema"] = "planning/1";
    json.erase("step_index");
    row->set_recovery_json(json.dump());
    const auto replay = [&] {
        return dispatch::journal::replay(trip.map.environment(), trip.request_data, trip.rows);
    };
    REQUIRE(replay());
    json["step_attempt"] = 2;
    row->set_recovery_json(json.dump());
    CHECK_FALSE(replay());
}

TEST_CASE("A pick after an earlier parking review never changes the area of an old State") {
    Journey trip{true, true};
    CHECK_FALSE(calculate_steps(trip.map));
    CHECK(trip.map.movement_review()->holds.at("R6") == movement::Hold::PendingLoad);
    ++trip.state.stamp.header_id;
    trip.state.stamp.received_at = fixture::arrival.wall;
    publish(trip.map, trip.state);
    const auto work = trip.map.begin(fixture::context, dispatch::Mode::Prepare).value();
    REQUIRE_FALSE(work->inputs.traffic.robots.front().geometry->pending_loads.empty());
    trip.map.finish(work->assess({256}), 2s).value();
    REQUIRE(trip.map.command_offers());
}

TEST_CASE("Forecast keeps the approach through a step without motion and turns only at the dead end") {
    auto graph = roads();
    SECTION("short round trip") {}
    SECTION("the next step alone takes over a minute") { graph.nodes.at(2).position.x = 80.; }
    graph.edges.push_back({"ba", "B", "A", {}, 1.});
    graph.edges.push_back({"cb", "C", "B", {}, 1.});
    assignment::Binding binding{};
    binding.source = {original, 1};
    binding.waiting_allowance = 60s;
    binding.assignment.candidate = {"M", "R6", "B", "B"};
    binding.mission = request("M", "B");
    binding.mission.requirements.steps.push_back({"B", {{"B", {}}}, {}, {}});
    binding.mission.requirements.steps.push_back({"A", {{"A", {}}}, {}, {}});
    traffic::ExecutionState first{};
    first.id = {original, "R6", "M-s0", "s0", 0};
    first.origin = "A";
    first.edges = {"ab"};
    first.position_tolerance_m = .1;
    const auto legs = assignment::forecast_steps(prepare(original, graph), binding, first,
                                                 fixture::profile(), rt::unloaded(), {256});
    REQUIRE(legs);
    CHECK(legs->at(1).edges.empty());
    CHECK(legs->at(2).edges == std::vector<std::string>{"bc", "cb", "ba"});
}

TEST_CASE("A to S to B must use the same physical station approach across both legs") {
    traffic::NetworkDefinition graph{
        .nodes = {{"P", {-4, 0}}, {"A", {0, 0}}, {"X", {4, 0}}, {"Y", {8, 0}}, {"B", {12, 0}}},
        .edges = {{"pa", "P", "A", {}, 1.}, {"ax", "A", "X", {}, 1.}, {"yb", "Y", "B", {}, 1.}},
        .stations = {{"S", traffic::StationKind::Loading, {6., 2.}, {"X", "Y"}}}};
    dispatch::Command start{};
    start.decision = traffic::Decision::Start;
    start.next.id = {original, "R6", "M-s0", "s0", 0};
    start.next.origin = "P";
    start.next.edges = {"pa"};
    start.next.position_tolerance_m = 0.1;
    auto& binding = start.binding;
    binding.source = {original, 1};
    binding.waiting_allowance = 60s;
    binding.assignment.candidate = {"M", "R6", "A", "A"};
    binding.mission = request("M", "A");
    binding.mission.requirements.steps.push_back({"S", {{"X", {}}, {"Y", {}}}, {}, {}});
    binding.mission.requirements.steps.push_back({"B", {{"B", {}}}, {}, {}});
    const auto forecast = [&] {
        return assignment::forecast_steps(prepare(original, graph), binding, start.next,
                                          fixture::profile(), rt::unloaded(), {256});
    };
    CHECK_FALSE(forecast());
    graph.edges.push_back({"xy", "X", "Y", {}, 1.});
    const auto chain = forecast().value();
    REQUIRE(chain.size() == 3);
    CHECK(chain[1].arrival == chain[2].origin);
    CHECK(chain[2].arrival == "B");
}

TEST_CASE("The journal rejects a disconnected future leg before restoring any execution") {
    Journey trip;
    trip.start();
    auto changed = trip.accepted;
    auto* move = changed.mutable_mission()->mutable_nodes(1)->mutable_move();
    move->mutable_nodes(0)->set_node_id("A");
    move->mutable_nodes(0)->set_x(0.);
    trip.rows.front().mutable_command()->set_request_proto(changed.SerializeAsString());
    CHECK_FALSE(dispatch::journal::replay(trip.map.environment(), trip.request_data, trip.rows));
}

} // namespace
} // namespace fleet_control::planning::assignment_test
