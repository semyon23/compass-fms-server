#include "AssignmentFixture.hpp"

namespace fleet_control::planning::assignment_test {

TEST_CASE("A work request runs both estimate stages and leaves the map untouched") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto before = map.state();
    REQUIRE(map.needs_assignment());
    const auto result = choose(map);
    REQUIRE(result.selection().has_value());
    const auto& choice = *result.selection();
    CHECK(choice.status == mission::AssignmentStatus::Complete);
    REQUIRE(choice.assignments.size() == 1);
    CHECK(choice.assignments.front().candidate == mission::Candidate{"M", "R6", "B", "B"});
    CHECK(choice.assignments.front().approach.time == 4s);
    CHECK(choice.assignments.front().approach.empty_distance_m == 4.);
    CHECK(result.metrics().initial_estimates == 1);
    CHECK(result.metrics().reverse_searches == 1);
    CHECK(result.metrics().timed_searches == 1);
    CHECK(result.metrics().selections == 3);
    CHECK(map.state() == before);
    CHECK(map.running());
    fails_with(map.begin(fixture::context), MapFailure::Running);
}

TEST_CASE("A long approach can be assigned without releasing the entire route") {
    PlanningRegistry registry{release_to_b};
    traffic::NetworkDefinition graph{
        .nodes = {{"A", {0, 0}}, {"B", {32, 0}}, {"C", {62.58, 0}}},
        .edges = {{"ab", "A", "B", {}, 1.}, {"bc", "B", "C", {}, 1.}}
    };
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    bind_selected(map);
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    const auto& route = offers->commands.at("R6")->next;
    CHECK(route.edges == std::vector<std::string>{"ab", "bc"});
    CHECK(route.base_end == 1);
}

TEST_CASE("Group selection rules out unreachable pairs before SIPP") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    const auto result = choose(map);
    CHECK(proposed(result) == std::vector<mission::Candidate>{{"M1", "R6", "B", "B"},
                                                             {"M2", "R7", "D", "D"}});
    CHECK(result.metrics().initial_estimates == 4);
    CHECK(result.metrics().reverse_searches == 2);
    CHECK(result.metrics().timed_searches == 2);
}

TEST_CASE("A blocked approach lets the mission planner select a different robot") {
    PlanningRegistry registry;
    traffic::NetworkDefinition graph{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {8, 0}}, {"D", {8, -12}}},
        .edges = {{"ab", "A", "B", {}, 1.}, {"bc", "B", "C", {}, 1.}, {"dc", "D", "C", {}, 1.}}
    };
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    place(map, "R6", "A");
    place(map, "R7", "D");
    place(map, "R8", "B");
    map.set_access("R8", {mission::Availability::Busy, "OPERATING", {}}).value();
    map.set_queue({{request("M", "C")}, {}});
    const auto result = choose(map);
    REQUIRE(proposed(result) == std::vector<mission::Candidate>{{"M", "R7", "C", "C"}});
    CHECK(result.metrics().initial_estimates == 2);
    CHECK(result.metrics().reverse_searches == 1);
    CHECK(result.metrics().timed_searches == 2);
    CHECK(result.selection()->assignments.front().approach.time == 12s);
}

TEST_CASE("A stationary robot without a mission still blocks the target") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    place(map, "R7", "B");
    map.set_queue({{request("M", "B", "R6")}, {}});
    const auto result = choose(map);
    REQUIRE(result.selection().has_value());
    CHECK(result.selection()->assignments.empty());
    CHECK(result.selection()->waiting.at(0).reason == mission::WaitReason::TemporarilyBlocked);
    CHECK(result.metrics().initial_estimates == 1);
}

TEST_CASE("A busy addressed robot cannot be replaced even when another robot is ready") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    place(map, "R7", "C");
    map.set_access("R7", {mission::Availability::Busy, "BUSY", {}}).value();
    map.set_queue({{request("M", "B", "R7")}, {}});
    const auto result = choose(map);
    REQUIRE(result.selection().has_value());
    CHECK(result.selection()->waiting.at(0).reason == mission::WaitReason::RequestedRobotUnavailable);
    CHECK(result.metrics().initial_estimates == 0);
    CHECK(result.metrics().timed_searches == 0);
    REQUIRE(map.apply_assignments(result, fixture::arrival, {}).has_value());
    CHECK_FALSE(map.needs_assignment());
    map.set_access("R7", fixture::available()).value();
    CHECK(map.needs_assignment());
}

TEST_CASE("The waiting allowance limits neither driving nor assignment computation") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    SECTION("driving takes longer than the waiting allowance") {
        const auto result = choose(map, {3999ms});
        REQUIRE(proposed(result).size() == 1);
        CHECK(result.selection()->assignments.front().approach.time == 4s);
        CHECK(result.metrics().timed_searches == 1);
    }
    SECTION("freshness depends on State even with a small allowance") {
        const auto result = choose(map, {1ms});
        REQUIRE(proposed(result).size() == 1);
        auto now = fixture::arrival;
        now.elapsed += 2ms;
        now.wall += 2ms;
        CHECK(map.apply_assignments(result, now, proposed(result)).has_value());
    }
    SECTION("missing allowance") {
        fails_with(map.begin_assignment(fixture::context, {}), MapFailure::InvalidAssignmentPolicy);
        CHECK_FALSE(map.running());
    }
    SECTION("zero time budget") {
        fails_with(map.begin_assignment(fixture::context, {60s, 0ms}), MapFailure::InvalidAssignmentPolicy);
    }
}

TEST_CASE("The selected arrival matches the permitted entrance even if another entrance is nearer") {
    PlanningRegistry registry;
    auto graph = roads();
    graph.stations = {{"bay", traffic::StationKind::Loading, {6, 2}, {"B", "C"}}};
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    park(map);
    auto job = request("M", "bay");
    auto& step = job.requirements.steps.front();
    step.arrivals = {{"B", {}}, {"C", {}}};
    step.arrivals.front().station.allowed_robot_ids = std::vector<std::string>{"R7"};
    map.set_queue({{job}, {}});
    const auto result = choose(map);
    REQUIRE(proposed(result) == std::vector<mission::Candidate>{{"M", "R6", "bay", "C"}});
    CHECK(result.selection()->assignments.front().approach.time == 8s);
    CHECK(result.metrics().initial_estimates == 1);
}

TEST_CASE("A malformed mission cannot become an assignment or release existing rights") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    map.set_queue({{request("M", "B"), request("M", "C")}, {}});
    const auto result = choose(map);
    REQUIRE_FALSE(result.selection().has_value());
    CHECK(std::get<mission::PlanningError>(result.selection().error()) == mission::PlanningError::DuplicateMissionId);
    CHECK_FALSE(map.apply_assignments(result, fixture::arrival, {}).has_value());
    CHECK_FALSE(map.running());
    CHECK(map.state() == traffic::PlanningState{});
}

TEST_CASE("Expiration during filtering returns no tentative pairs or route searches") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto work = map.begin_assignment(fixture::context, policy).value();
    int calls = 0;
    const auto result = PlanningCoordinator{}.assign(work, [&] {
        return ++calls == 1 ? frozen() : frozen() + 50ms;
    });
    REQUIRE(result.selection().has_value());
    CHECK(result.selection()->status == mission::AssignmentStatus::Partial);
    CHECK(result.selection()->assignments.empty());
    CHECK(result.selection()->waiting.at(0).reason == mission::WaitReason::TimeLimit);
    CHECK(result.metrics().elapsed == 50ms);
    CHECK(result.metrics().reverse_searches == 0);
}

TEST_CASE("A second slice reuses estimates only on the same unchanged input") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto work = map.begin_assignment(fixture::context, policy).value();
    // Ищем остановку после первой оценки без зависимости от числа проверок внутри алгоритма.
    for (int limit = 1; limit < 300; ++limit) {
        int calls = 0;
        const auto result = PlanningCoordinator{}.assign(work, [&] {
            return ++calls <= limit ? frozen() : frozen() + 50ms;
        });
        REQUIRE(result.selection().has_value());
        if (!result.metrics().initial_estimates || result.selection()->status != mission::AssignmentStatus::Partial)
            continue;
        REQUIRE(map.apply_assignments(result, fixture::arrival, {}).has_value());
        CHECK(map.needs_assignment());
        SECTION("same snapshot") {
            const auto next = map.begin_assignment(fixture::context, policy).value();
            CHECK(next->id() == work->id());
            CHECK_FALSE(map.abandon_assignment(work));
            fails_with(map.apply_assignments(result, fixture::arrival, {}), MapFailure::OutdatedResult);
            REQUIRE(map.running());
            const auto completed = PlanningCoordinator{}.assign(next, frozen);
            CHECK(completed.metrics().reused_estimates == 1);
            CHECK(completed.metrics().initial_estimates == 0);
            CHECK(proposed(completed).size() == 1);
        }
        SECTION("new queue") {
            map.set_queue({{request("other", "C")}, {}});
            const auto next = map.begin_assignment(fixture::context, policy).value();
            CHECK(next->id() != work->id());
            const auto completed = PlanningCoordinator{}.assign(next, frozen);
            CHECK(completed.metrics().reused_estimates == 0);
            CHECK(proposed(completed).at(0).mission_id == "other");
        }
        return;
    }
    FAIL("No interruption between preliminary and confirmed estimates");
}

TEST_CASE("Selective refinement matches checking every feasible pair for the same goal") {
    PlanningRegistry registry;
    traffic::NetworkDefinition graph{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {12, 0}}},
        .edges = {{"ab", "A", "B", {}, 1.}, {"cb", "C", "B", {}, 1.}}
    };
    registry.add(prepare(original, graph)).value();
    auto& map = *registry.find("floor");
    place(map, "R6", "A");
    place(map, "R7", "C");
    map.set_queue({{request("M", "B")}, {}});
    const auto calculation = map.begin(fixture::context).value();
    const auto& snapshot = calculation->inputs.assignments;
    const auto candidates = mission::MissionPlanner{}.prepare_candidates(snapshot).value();
    std::vector<mission::PairEstimate> costs;
    for (const auto& pair : candidates.candidates) {
        const auto& input = calculation->inputs.traffic;
        const auto window = traffic::RoutingWindow::for_route(policy.waiting_allowance, traffic::StopContext{},
                                                              fixture::context.idle_tolerance_m.value_or(0.));
        const auto route = traffic::TrafficPlanner{}.evaluate_route(
            {*calculation->environment, input, *calculation->prior},
            {pair.mission_id, pair.robot_id, pair.target_id, window}).value();
        const auto time = route.schedule->visits.back().arrival - input.now;
        costs.push_back({snapshot.id, pair, mission::ApproachCost{time, route.length_m}});
    }
    const auto full = mission::MissionPlanner{}.assign(snapshot, costs).value();
    REQUIRE(map.abandon(calculation->id()));
    const auto result = choose(map);
    REQUIRE(full.assignments.size() == 1);
    REQUIRE(proposed(result).at(0) == full.assignments.front().candidate);
    CHECK(result.selection()->assignments.front().approach.time == full.assignments.front().approach.time);
    CHECK(result.selection()->assignments.front().approach.empty_distance_m ==
          full.assignments.front().approach.empty_distance_m);
    CHECK(costs.size() == 2);
    CHECK(result.metrics().timed_searches == 1);
}

TEST_CASE("A confirmed stop inside the start radius is eligible for a real timed approach") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    auto next = fixture::reading(11);
    next.facts.position.x = 0.27;
    publish(map, next);
    auto settings = fixture::context;
    settings.start_position_tolerance_m = .30;
    const auto result = PlanningCoordinator{}.assign(map.begin_assignment(settings, policy).value(), frozen);
    REQUIRE(result.selection().has_value());
    REQUIRE(result.selection()->assignments.size() == 1);
    CHECK(result.selection()->assignments.front().approach.time > 0ms);
    CHECK(result.selection()->assignments.front().candidate.robot_id == "R6");
}

TEST_CASE("A deadline can return a confirmed independent group while its neighbour waits") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    const auto work = map.begin_assignment(fixture::context, policy).value();
    for (int limit = 1; limit < 500; ++limit) {
        int calls = 0;
        const auto result = PlanningCoordinator{}.assign(work, [&] {
            return ++calls <= limit ? frozen() : frozen() + 50ms;
        });
        REQUIRE(result.selection().has_value());
        const auto& choice = *result.selection();
        if (choice.status != mission::AssignmentStatus::Partial || choice.assignments.empty()) continue;
        REQUIRE(choice.assignments.size() == 1);
        CHECK(choice.waiting.at(0).reason == mission::WaitReason::TimeLimit);
        const auto applied = map.apply_assignments(result, fixture::arrival, proposed(result)).value();
        CHECK(applied.bindings.size() == 1);
        CHECK(applied.queue.skips.empty());
        const auto rest = choose(map);
        CHECK(rest.metrics().reused_estimates == 0);
        REQUIRE(proposed(rest).size() == 1);
        CHECK(proposed(rest).front().mission_id == choice.waiting.at(0).mission_id);
        return;
    }
    FAIL("No independent group survived the deadline");
}

} // namespace fleet_control::planning::assignment_test
