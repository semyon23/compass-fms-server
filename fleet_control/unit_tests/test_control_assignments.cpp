#include "assignment/AssignmentReports.hpp"
#include "missions/MissionTrace.hpp"
#include "assignment/PlanningAssignments.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionRecords.hpp"
#include "planning/tests/AssignmentFixture.hpp"
#include "unit_tests/MissionFixture.hpp"

#include <array>
#include <utility>

namespace fleet_control::planning::assignment_test {
namespace {

Mission delivery(std::string id, std::string goal, std::string robot = {}) {
    auto job = mission_fixture::request(std::move(id));
    job.steps = {{std::move(goal)}};
    job.step_states.resize(1);
    job.requested_robot_id = std::move(robot);
    return job;
}

void connect(MapPlanningContext& map, MissionCatalog& catalog) {
    const auto deferred = assignment::synchronize(map, {}, catalog,
        [&catalog](const auto& decisions) { return catalog.bind(decisions); });
    REQUIRE(deferred.empty());
}

TEST_CASE("The accepted assignment exposes the actual approach without a second selection") {
    MissionCatalog catalog;
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = add(registry);
    park(map);
    auto job = delivery("M", "B");
    SECTION("automatic") {}
    SECTION("requested") { job.requested_robot_id = "R6"; }
    REQUIRE(catalog.accept(job));
    connect(map, catalog);
    const auto selection = choose(map);
    const auto pairs = proposed(selection);
    REQUIRE(pairs.size() == 1);
    const auto applied = map.apply_assignments(selection, fixture::arrival, pairs).value();
    const auto decisions = assignment::reports(applied, [](const auto&) { return "registration-6"; });
    auto& selected = *catalog.find("M");
    const auto revision = catalog.revision("floor");
    REQUIRE(assignment::apply_report(selected, decisions.at("M"), applied.evaluated_at_ms, 21001));
    catalog.record_trace(selected, 21001);
    CHECK(catalog.revision("floor") == revision);
    const auto& summary = selected.trace.assignment;
    const auto& approach = applied.bindings.at(0).assignment.approach;
    CHECK(summary.at("reasonCode") == (job.requested_robot_id.empty() ? "GROUP_ASSIGNMENT" : "REQUESTED_ROBOT_SELECTED"));
    CHECK(summary.at("arrivalMs") == approach.time.count());
    CHECK(summary.at("emptyDistanceM") == approach.empty_distance_m);
    CHECK(summary.at("registrationId") == "registration-6");
    REQUIRE(selected.trace.candidates);
    REQUIRE_FALSE(selected.trace.candidates->empty());
    CHECK_FALSE(mission_json(selected).contains("_assignmentCandidates"));
    const auto saved = mission_records::save(catalog.begin_batch().at("M"));
    const auto restored = mission_records::decode(saved.mission());
    REQUIRE(restored.trace.candidates);
    CHECK(*restored.trace.candidates == *selected.trace.candidates);
    REQUIRE(saved.events_size() > 0);
    CHECK(saved.events(saved.events_size() - 1).type() == "ASSIGNMENT_DECIDED");
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("A busy requested robot cannot absorb an automatic assignment or restart its wait") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    MissionCatalog catalog;
    auto active = delivery("active", "B");
    REQUIRE(mission_lifecycle::assign(active, "R6", 2000));
    REQUIRE(catalog.accept(active));
    auto direct = delivery("M", "B", "R6");
    mission_trace::enqueue(direct, 1000);
    REQUIRE(catalog.accept(direct));
    REQUIRE(catalog.accept(delivery("N", "D")));
    connect(map, catalog);
    const auto selection = choose(map);
    const auto pairs = proposed(selection);
    REQUIRE(pairs.size() == 1);
    const auto group = map.apply_assignments(selection, fixture::arrival, pairs).value();
    const auto reports = assignment::reports(group, [](const auto& robot) { return "registration-" + robot; });
    CHECK(reports.at("N").robot == "R7");
    auto& job = *catalog.find("M");
    REQUIRE(assignment::apply_report(job, reports.at("M"), group.evaluated_at_ms, 21010));
    REQUIRE(job.trace.wait);
    CHECK(job.trace.wait->reason == "REQUESTED_ROBOT_BUSY");
    CHECK(job.trace.wait->since == 1000);
    CHECK(job.trace.wait->reason_since == 21010);
    REQUIRE(job.trace.candidates);
    CHECK(job.trace.candidates->at(0).at("reasonCode") == "BUSY");
    CHECK_FALSE(assignment::apply_report(job, reports.at("M"), 22000, 22010));
    CHECK(job.requested_robot_id == "R6");
    CHECK(job.robot_id.empty());
    mission_trace::enqueue(job, 23000);
    CHECK_FALSE(assignment::apply_report(job, reports.at("M"), 22000, 23010));
}

TEST_CASE("Control assigns 20 queued missions to 30 robots without granting movement") {
    traffic::NetworkDefinition lanes;
    MissionCatalog catalog;
    for (int i = 0; i < 30; ++i) {
        const auto id = std::to_string(i);
        lanes.nodes.push_back({"A" + id, {0., 6. * i}});
        lanes.nodes.push_back({"B" + id, {4., 6. * i}});
        lanes.edges.push_back({"E" + id, "A" + id, "B" + id, {}, 1.});
        if (i < 20) REQUIRE(catalog.accept(delivery("M" + id, "B" + id)));
    }
    PlanningRegistry registry;
    registry.add(prepare(original, std::move(lanes))).value();
    auto& map = *registry.find("floor");
    for (int i = 0; i < 30; ++i) place(map, "R" + std::to_string(i), "A" + std::to_string(i));
    connect(map, catalog);

    const auto options = assignment::selection({50ms, 2, 60s, 300s}, 60s, {});
    const auto review = choose(map, options.policy);
    REQUIRE(review.selection());
    CHECK(review.metrics().initial_estimates == 600);
    CHECK(review.metrics().reverse_searches == 20);
    CHECK(review.metrics().timed_searches == 20);
    CHECK(catalog.busy_robots().empty());
    const auto pairs = options.select(review);
    REQUIRE(pairs.size() == 20);
    const auto applied = map.apply_assignments(review, fixture::arrival, pairs).value();
    CHECK(applied.bindings.size() == 20);
    CHECK(catalog.busy_robots().size() == 20);
    CHECK(catalog.queued_on("floor").empty());
    CHECK(catalog.begin_batch().size() == 20);
    for (int i = 0; i < 20; ++i) {
        const auto id = std::to_string(i);
        REQUIRE(map.binding("R" + id));
        CHECK(map.binding("R" + id)->mission.mission_id == "M" + id);
        CHECK(catalog.latest("M" + id)->robot_id == "R" + id);
    }
    CHECK(map.state() == traffic::PlanningState{});
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("A new step or retry invalidates a prepared start even while the mission stays running") {
    MissionCatalog catalog;
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = add(registry);
    park(map);
    auto request = delivery("M", "B");
    request.steps.push_back({"C"});
    request.step_states.resize(2);
    REQUIRE(catalog.accept(request));
    connect(map, catalog);
    bind_selected(map);
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    auto& job = *catalog.find("M");
    job.state = "RUNNING";
    job.current_step = 0;
    job.step_states[0].state = "RUNNING";
    job.step_states[0].attempts = 1;
    catalog.publish(job, 21000, "dispatch", 0);
    const auto revision = catalog.revision("floor");
    SECTION("same step retried") { job.step_states[0].attempts = 2; }
    SECTION("next step") {
        job.current_step = 1;
        job.step_states[0].state = "COMPLETED";
        job.step_states[1].state = "RUNNING";
        job.step_states[1].attempts = 1;
    }
    catalog.publish(job, 21001, "dispatch", 0);
    CHECK(catalog.revision("floor") > revision);
    const std::array selected{dispatch::Selection{"R6", "stale"}};
    fails_with(map.install_commands(*offers, selected, 2s), MapFailure::OutdatedResult);
    CHECK(map.state().commands.empty());
}

TEST_CASE("Cancellation after assignment blocks movement at every handoff without releasing a pending route") {
    MissionCatalog catalog;
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = add(registry);
    park(map);
    REQUIRE(catalog.accept(delivery("M", "C")));
    connect(map, catalog);
    bind_selected(map);
    const auto cancel = [&] {
        auto& job = *catalog.find("M");
        REQUIRE(mission_lifecycle::request_cancel(job, 21000) == mission_lifecycle::Cancel::NotifyDispatch);
        catalog.publish(job, 21000, "operator", 0);
    };
    SECTION("before the calculation") {
        cancel();
        const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
        CHECK(work->holds.at("R6") == movement::Hold::Stopped);
        CHECK(work->inputs.traffic.movements.empty());
        CHECK(work->inputs.traffic.robots.size() == 1);
        REQUIRE(map.abandon(work->id()));
    }
    const auto prepare_start = [&] {
        const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
        map.finish(work->assess({256}), 2s).value();
        const auto offers = map.command_offers();
        REQUIRE(offers);
        return offers;
    };
    const std::array selected{dispatch::Selection{"R6", "command"}};
    SECTION("after calculation") {
        const auto offers = prepare_start();
        cancel();
        fails_with(map.install_commands(*offers, selected, 2s), MapFailure::OutdatedResult);
        CHECK(map.state().commands.empty());
    }
    SECTION("after installation") {
        const auto offers = prepare_start();
        const auto ticket = map.install_commands(*offers, selected, 2s).value().front();
        cancel();
        fails_with(map.take_command(ticket, 2s), MapFailure::OutdatedResult);
        CHECK(map.state().reservations.robots.at("R6").route->pending);
        CHECK(map.report_command(ticket, dispatch::Delivery::CancelledBeforeSend, 2s).value() ==
              dispatch::Handling::CancelledBeforeSend);
        CHECK_FALSE(map.state().reservations.robots.at("R6").route);
    }
}

TEST_CASE("Group cost beats assigning the closest robot to the first queued job") {
    // R6 → X = 4, R6 → Y = 5, R7 → X = 8, R7 → Y = 13.
    // Два назначения с суммой 13 с выгоднее жадного выбора с суммой 17 с.
    traffic::NetworkDefinition graph{
        .nodes = {{"A", {0, 0}}, {"D", {12, 0}}, {"X", {4, 0}}, {"Y", {0, 5}}},
        .edges = {{"ax", "A", "X", {}, 1.}, {"ay", "A", "Y", {}, 1.},
                  {"dx", "D", "X", {}, 1.}, {"dy", "D", "Y", {}, 1.}}
    };
    PlanningRegistry registry;
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    place(map, "R6", "A");
    place(map, "R7", "D");
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("M1", "X")));
    REQUIRE(catalog.accept(delivery("M2", "Y")));
    connect(map, catalog);
    bind_selected(map, 2);
    CHECK(catalog.latest("M1")->robot_id == "R7");
    CHECK(catalog.latest("M2")->robot_id == "R6");
}

TEST_CASE("The closest robot remains available for a second addressed mission in the same group") {
    // Слияние в X. Миссии завершаются за перекрёстком, где разрешена остановка.
    traffic::NetworkDefinition roads{
        .nodes = {{"A", {0, 0}}, {"X", {4, 0}}, {"B", {8, 0}}, {"C", {12, 0}}, {"D", {4, -12}}},
        .edges = {{"ax", "A", "X", {}, 1.}, {"dx", "D", "X", {}, 1.},
                  {"xb", "X", "B", {}, 1.}, {"bc", "B", "C", {}, 1.}}
    };
    PlanningRegistry registry;
    registry.add(prepare(original, roads)).value();
    auto& map = *registry.find("floor");
    place(map, "R6", "A");
    place(map, "R7", "D");
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("auto", "B")));
    REQUIRE(catalog.accept(delivery("direct", "C", "R6")));
    connect(map, catalog);
    bind_selected(map, 2);
    CHECK(catalog.latest("auto")->robot_id == "R7");
    CHECK(catalog.latest("direct")->robot_id == "R6");
}

TEST_CASE("A catalog assignment wins over an idle State and preserves an addressed request") {
    PlanningRegistry registry;
    auto& map = add(registry);
    place(map, "R6", "A");
    place(map, "R7", "C");
    MissionCatalog catalog;
    auto previous = delivery("active", "B");
    REQUIRE(mission_lifecycle::assign(previous, "R6", 2000));
    REQUIRE(catalog.accept(previous));
    REQUIRE(catalog.accept(delivery("direct", "B", "R6")));
    connect(map, catalog);
    const auto review = choose(map);
    REQUIRE(review.selection());
    CHECK(review.selection()->waiting.at(0).reason == mission::WaitReason::RequestedRobotUnavailable);
    CHECK(review.metrics().initial_estimates == 0);
    REQUIRE(map.apply_assignments(review, fixture::arrival, {}));
    CHECK(catalog.latest("direct")->state == "QUEUED");
    CHECK_FALSE(catalog.has_writes());
}

TEST_CASE("A late cancellation or another assignment rejects the entire group before the first write") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("M1", "B")));
    REQUIRE(catalog.accept(delivery("M2", "D")));
    connect(map, catalog);
    const auto review = choose(map);
    const auto pairs = proposed(review);
    REQUIRE(pairs.size() == 2);
    SECTION("one cancellation on the same map") {
        auto& second = *catalog.find("M2");
        REQUIRE(mission_lifecycle::request_cancel(second, 20000) == mission_lifecycle::Cancel::ClosedInQueue);
        catalog.publish(second, 20000, "operator", 0);
    }
    SECTION("the last robot is now busy on another map") {
        auto job = delivery("other", "D");
        job.map_id = "other";
        REQUIRE(mission_lifecycle::assign(job, "R7", 20000));
        REQUIRE(catalog.accept(job));
    }
    fails_with(map.apply_assignments(review, fixture::arrival, pairs), MapFailure::OutdatedResult);
    CHECK_FALSE(map.binding("R6"));
    CHECK_FALSE(map.binding("R7"));
    CHECK(catalog.latest("M1")->state == "QUEUED");
    CHECK_FALSE(catalog.begin_batch().contains("M1"));
}

TEST_CASE("Catalog binding validates every address, identity and skip before publication") {
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("A", "B", "R6")));
    REQUIRE(catalog.accept(delivery("B", "C")));
    MissionCatalog::Decisions group{"floor", catalog.revision("floor"), 20000, {{"A", 1000, "R6"}}, {}};
    SECTION("different requested robot") { group.assignments.front().robot = "R7"; }
    SECTION("different queue entry") { group.assignments.front().queued_at = 999; }
    SECTION("duplicate robot") { group.assignments.push_back({"B", 1000, "R6"}); }
    SECTION("skip for a bound job") { group.skips.push_back({"A", 1000, 1}); }
    SECTION("skip for a missing job") { group.skips.push_back({"unknown", 1000, 1}); }
    CHECK_FALSE(catalog.bind(group));
    CHECK_FALSE(catalog.has_writes());
    CHECK(catalog.busy_robots().empty());
}

TEST_CASE("Queue protection precedes HIGH and always yields to CRITICAL") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    MissionCatalog catalog;
    auto protected_job = delivery("older", "B");
    protected_job.priority = 0;
    protected_job.confirmed_skips = 2;
    auto urgent = delivery("urgent", "B");
    urgent.priority = 2;
    urgent.created_at_ms = urgent.updated_at_ms = 15000;
    std::string winner = "older";
    SECTION("confirmed skips") {}
    SECTION("waiting time from the configured policy") { protected_job.confirmed_skips = 0; }
    SECTION("critical") { urgent.priority = 3; winner = "urgent"; }
    REQUIRE(catalog.accept(protected_job));
    REQUIRE(catalog.accept(urgent));
    connect(map, catalog);
    const auto wait = protected_job.confirmed_skips ? 60s : 20s;
    const auto settings = assignment::selection({50ms, 2, wait, 300s}, 60s, {});
    const auto review = choose(map, settings.policy);
    const auto pairs = settings.select(review);
    REQUIRE(pairs.size() == 1);
    CHECK(pairs.front().mission_id == winner);
}

TEST_CASE("Only confirmed competition updates durable queue history") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("M1", "B")));
    REQUIRE(catalog.accept(delivery("M2", "B")));
    connect(map, catalog);
    const auto review = choose(map);
    const auto pairs = proposed(review);
    REQUIRE(pairs.size() == 1);
    CHECK_FALSE(catalog.has_writes());
    REQUIRE(map.apply_assignments(review, fixture::arrival, pairs));
    fails_with(map.apply_assignments(review, fixture::arrival, pairs), MapFailure::OutdatedResult);
    const auto& writes = catalog.begin_batch();
    REQUIRE(writes.size() == 2);
    fms::database::v1::ListActiveMissionsResponse active;
    for (const auto& [id, write] : writes)
        *active.add_missions() = mission_records::save(write).mission();
    const auto restored = mission_records::restore(active);
    REQUIRE(restored.latest("M2"));
    CHECK(restored.latest("M2")->confirmed_skips == 1);
    CHECK(restored.latest("M2")->state == "QUEUED");
    CHECK(same_request(*restored.latest("M2"), delivery("M2", "B")));
    CHECK(restored.busy_robots().contains("R6"));
    CHECK(writes.at("M2").history.empty());
}

TEST_CASE("A time slice with no confirmed pair preserves the catalog and resumes on the same input") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    MissionCatalog catalog;
    REQUIRE(catalog.accept(delivery("M", "B")));
    connect(map, catalog);
    const auto options = assignment::selection({17ms, 3, 70s, 300s}, 45s, {});
    REQUIRE(options.policy == assignment::Policy{45s, 17ms, 3, 70s});
    auto work = map.begin_assignment(fixture::context, options.policy).value();
    const auto review = PlanningCoordinator{}.assign(work, [first = true]() mutable {
        return std::exchange(first, false) ? frozen() : frozen() + 17ms;
    });
    REQUIRE(review.selection());
    CHECK(review.selection()->status == mission::AssignmentStatus::Partial);
    const auto pairs = options.select(review);
    REQUIRE(pairs.empty());
    REQUIRE(map.apply_assignments(review, fixture::arrival, pairs));
    CHECK(map.has_paused_assignment());
    CHECK_FALSE(catalog.has_writes());
    const auto resumed = choose(map, options.policy);
    const auto accepted = options.select(resumed);
    REQUIRE(accepted.size() == 1);
    REQUIRE(map.apply_assignments(resumed, fixture::arrival, accepted));
    CHECK(catalog.latest("M")->state == "ASSIGNED");
}

} // namespace
} // namespace fleet_control::planning::assignment_test
