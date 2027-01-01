#include "../support/SelectiveFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;
using enum CommandOutcome;
constexpr AdmissionOptions periodic{.horizon = BaseHorizon{8., 4., 200ms}};
using Checked = std::set<std::string, std::less<>>;

PlanningResult compare_reviews(const MotionFixture& fleet, AdmissionOptions policy = periodic) {
    const auto selected = select_base(fleet, policy);
    policy.review_mode = BaseReviewMode::Full;
    const auto full = select_base(fleet, policy);
    CHECK(full.base_checks.size() == full.plans.size());
    CHECK(selected.plans == full.plans);
    CHECK(selected.motion == full.motion);
    CHECK(selected.flow == full.flow);
    CHECK(selected.proposals == full.proposals);
    CHECK(selected.waiting.dependencies == full.waiting.dependencies);
    CHECK(selected.waiting.cycles == full.waiting.cycles);
    CHECK(selected.waiting.returns == full.waiting.returns);
    CHECK(selected.reservations == full.reservations);
    CHECK(selected.review_at == full.review_at);
    CHECK(selected.connection_losses == full.connection_losses);
    CHECK(selected.unreconciled == full.unreconciled);
    return selected;
}

FlowFixture waiting_fleet(int count = 10) {
    auto fleet = selective_fleet(count);
    const auto first = compare_reviews(fleet);
    REQUIRE(first.base_checks.size() == count);
    REQUIRE(std::ranges::all_of(first.plans, [](const auto& plan) { return plan.required.empty(); }));
    complete(fleet, first, NotIssued);
    return fleet;
}

TEST_CASE("One State releases two approaches but not the next follower", "[selective]") {
    for (int count : {10, 20, 50}) {
        CAPTURE(count);
        auto fleet = waiting_fleet(count);
        fleet.advance(4050ms);
        fleet.at_node(1);
        const auto result = compare_reviews(fleet);
        CHECK(result.base_checks == Checked{"R1", "R2", "R7"});
        CHECK(choice(fleet, "R3", periodic).blocker == "R2");
        CHECK(choice(fleet, "R2", periodic).base_end == 2);
        CHECK(std::ranges::count_if(result.plans, [](const auto& plan) { return !plan.required.empty(); }) == 1);
    }
}

TEST_CASE("Unchanged progress refreshes only the sender, with a fixed control deadline", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.advance(4070ms);
    const auto refreshed = compare_reviews(fleet);
    CHECK(refreshed.base_checks.empty());
    complete(fleet, refreshed, NotIssued);
    CHECK(fleet.state.observations.at("R1").observed_at == 4070ms);
    CHECK(fleet.state.observations.at("R2").observed_at == 4000ms);
    CHECK(fleet.state.control_review_at == 4200ms);
    fleet.snapshot.now = 4100ms;
    fleet.sample().observed_at = fleet.snapshot.now;
    const auto duplicate = compare_reviews(fleet);
    CHECK(duplicate.base_checks.empty());
    complete(fleet, duplicate, NotIssued);
    CHECK(fleet.state.observations.at("R1").observed_at == 4070ms);
    CHECK(fleet.state.control_review_at == 4200ms);
}

TEST_CASE("Lost or stale dependencies and global policy changes force a full review", "[selective]") {
    auto fleet = waiting_fleet();
    auto policy = periodic;
    SECTION("table missing") { fleet.state.base_dependencies.reset(); }
    SECTION("incomplete") { fleet.state.base_dependencies->holds.erase("R2"); }
    SECTION("wrong source") { --fleet.state.base_dependencies->source.sequence; }
    SECTION("other environment") { ++fleet.state.base_dependencies->source.environment.revision; }
    SECTION("new gap") { fleet.snapshot.minimum_robot_gap_m = 0.1; }
    SECTION("new zone") { fleet.snapshot.conflict_zones["z"] = rectangle(-2, -2, 2, 2); }
    SECTION("new threshold") { policy.horizon->base_extension_threshold_m = 3.; }
    SECTION("new command limit") { policy.max_new_edges = 1; }
    CHECK(compare_reviews(fleet, policy).base_checks.size() == 10);
}

TEST_CASE("Two simultaneous requests trigger two independent extension checks", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.snapshot.now = 4050ms;
    for (auto index : {3, 4}) {
        auto& sample = *fleet.snapshot.executions[index].observation;
        ++sample.sequence;
        sample.observed_at = fleet.snapshot.now;
        sample.extension_requested = true;
    }
    const auto result = compare_reviews(fleet);
    CHECK(result.base_checks == Checked{"R4", "R5"});
    CHECK(std::ranges::count_if(result.plans, [](const auto& plan) { return !plan.required.empty(); }) == 2);
    auto feedback = responses(result, Unknown);
    feedback.commands->at("R5") = {};
    complete(fleet, result, feedback);
    const auto next = compare_reviews(fleet);
    CHECK(next.base_checks == Checked{"R4", "R5"});
    CHECK(choice(fleet, "R4", periodic).required.empty());
    CHECK(choice(fleet, "R5", periodic).base_end == 2);
}

TEST_CASE("A review deadline and an expired State cannot be postponed by another sender", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.advance(4500ms);
    const auto due = compare_reviews(fleet);
    CHECK(due.base_checks.contains("R4"));
    CHECK(choice(fleet, "R4", periodic).base_end == 1);
    complete(fleet, due, NotIssued);
    fleet.advance(4501ms);
    const auto expired = compare_reviews(fleet);
    CHECK(expired.base_checks.contains("R4"));
    CHECK(choice(fleet, "R4", periodic).decision == Decision::InsufficientData);
    CHECK(expired.reservations.blocker("other", location(6, 16)));
}

TEST_CASE("Reconnect and clearance are applied together only after a verified State", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.sample().connected = false;
    const auto lost = compare_reviews(fleet);
    REQUIRE(lost.base_checks.contains("R1"));
    complete(fleet, lost, NotIssued);
    fleet.sample().connected = true;
    fleet.advance(4050ms);
    fleet.at_node(1);
    const auto held = compare_reviews(fleet);
    REQUIRE(held.motion.front().issue == MotionIssue::AwaitingReconnection);
    CHECK(choice(fleet, "R2", periodic).required.empty());
    complete(fleet, held, NotIssued);
    fleet.snapshot.reconnections["R1"] = {fleet.state.connection_losses.at("R1").snapshot, fleet.sample().sequence};
    const auto verified = compare_reviews(fleet);
    CHECK(verified.base_checks == Checked{"R1", "R2", "R7"});
    CHECK_FALSE(verified.reservations.blocker("other", location(0)));
}

TEST_CASE("A freshly occupied crossing replaces a previous blocker without changing the follower", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.advance(4100ms);
    fleet.at_node(1);
    fleet.add_idle("parked", "B", {0, 0});
    const auto blocked = compare_reviews(fleet);
    CHECK(blocked.base_checks == Checked{"R1", "R2", "R7"});
    CHECK(choice(fleet, "R7", periodic).blocker == "parked");
    complete(fleet, blocked, NotIssued);
    fleet.snapshot.robots.pop_back();
    CHECK(choice(fleet, "R2", periodic).blocker == "parked");
    CHECK(compare_reviews(fleet).base_checks.empty());
}

TEST_CASE("A mandatory exit and its removal wake the affected extension", "[selective]") {
    ReservationFixture fleet(timed_path(), 0);
    fleet.snapshot.required_exits.push_back({"R2", 1, location(5).area});
    fleet.add_idle("R2", "D", {12, 0});
    fleet.execution().edges.resize(1);
    const auto first = compare_reviews(fleet);
    REQUIRE(first.plans.front().required.empty());
    complete(fleet, first, NotIssued);
    CHECK(compare_reviews(fleet).base_checks.empty());
    fleet.snapshot.required_exits.clear();
    const auto released = compare_reviews(fleet);
    CHECK(released.base_checks == Checked{"R1"});
    CHECK(released.plans.front().base_end == 1);
}

TEST_CASE("A retained return can move another robot's first safe stop to the next node", "[selective]") {
    FlowFixture fleet({.nodes = {{"A", {0, 0}}, {"T", {5, 0}}, {"C", {-5, 0}}, {"P", {-10, 0}},
                                 {"X", {0, 2}}, {"Y", {12, 2}}},
                       .edges = {{"at", "A", "T"}, {"ta", "T", "A"}, {"ac", "A", "C"}, {"pc", "P", "C"},
                                 {"xy", "X", "Y"}, {"yx", "Y", "X"}}});
    fleet.set_path("R1", "A", {"at", "ta", "ac"}, 1);
    fleet.set_path("R2", "X", {"xy", "yx"}, 1);
    fleet.set_path("R3", "P", {"pc"}, 0);

    fleet.at_node(1);
    auto& second = fleet.snapshot.executions[1];
    second.observation->visit = 1;
    second.observation->node_id = fleet.snapshot.robots[1].node_id = "Y";
    for (auto i : {0, 1}) {
        auto& current = fleet.snapshot.executions[i];
        current.operations.push_back({"unload", 1, {}, 0ms});
        current.observation->status = MotionStatus::Operating;
    }
    fleet.accept();
    // Снятие прогноза R2 не освобождает выезд из Y. При зазоре 2 м он мешает R1 остановиться в A.
    second.edges.resize(1);

    SECTION("C remains available when there is room to stop at A") {
        CHECK(compare_reviews(fleet).plans.at(2).base_end == 1);
    }
    SECTION("C stays protected across feedback and loss of both forecasts") {
        fleet.snapshot.minimum_robot_gap_m = 2.;
        const auto result = compare_reviews(fleet);
        REQUIRE(result.waiting.cycles.empty());
        CHECK(result.flow.limits.at("R3").reason == FlowReason::RequiredExit);
        CHECK(result.plans.at(2).reason == FlowReason::RequiredExit);
        CHECK(result.plans.at(2).required.empty());

        complete(fleet, result, NotIssued);
        const auto repeated = compare_reviews(fleet);
        CHECK(repeated.plans.at(2).reason == FlowReason::RequiredExit);
        complete(fleet, repeated, NotIssued);
        fleet.execution().edges.resize(1);
        const auto removed = compare_reviews(fleet);
        CHECK(removed.plans.at(2).base_end == 0);
        CHECK(removed.plans.at(2).reason == FlowReason::RequiredExit);
    }
}

TEST_CASE("A new load, status or command changes only the relevant review", "[selective]") {
    auto fleet = waiting_fleet();
    auto& path = fleet.snapshot.executions[3];
    ++path.observation->sequence;
    SECTION("pallet") { fleet.snapshot.robots[3].geometry = loaded_robot(); }
    SECTION("waiting") { path.observation->status = MotionStatus::Waiting; }
    SECTION("accepted revision") {
        ++path.id.revision;
        path.observation->execution = path.id;
    }
    SECTION("command awaiting confirmation") { path.pending_extension = PendingExtension{"new", 2}; }
    SECTION("blocked continuation") { path.surroundings->first_blocked_edge = 1; }
    const auto result = compare_reviews(fleet);
    CHECK(result.base_checks == Checked{"R4"});
}

TEST_CASE("A blocked path can be replaced by a PBS detour without reusing the old refusal", "[selective]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.context().first_blocked_edge = 0;
    const auto hold = compare_reviews(fleet);
    REQUIRE(hold.plans.front().required.empty());
    complete(fleet, hold, NotIssued);
    request_move(fleet, "R1", "D");
    const auto result = compare_reviews(fleet);
    REQUIRE(result.plans.front().decision == Decision::Reroute);
    CHECK(result.base_checks == Checked{"R1"});
    CHECK(result.plans.front().edges == std::vector<std::string>{"ac", "cd"});
    auto feedback = responses(result, Accepted);
    ++feedback.commands->at("R1").execution->revision;
    const auto accepted = apply_to(fleet, result, feedback).value();
    CHECK_FALSE(accepted.base_dependencies->holds.contains("R1"));
    CHECK(accepted.reservations.robots.at("R1").route->edges == result.plans.front().edges);
}

TEST_CASE("An unissued offer is rechecked and a discarded pass cannot change the dependency table", "[selective]") {
    auto fleet = waiting_fleet();
    fleet.advance(4100ms);
    fleet.at_node(1);
    const auto offered = compare_reviews(fleet);
    const ExecutionFeedback discarded{offered.source, ApplicationStatus::Discarded};
    CHECK(apply_to(fleet, offered, discarded) == fleet.state);
    CHECK(compare_reviews(fleet).base_checks == offered.base_checks);
    complete(fleet, offered, NotIssued);
    const auto retry = compare_reviews(fleet);
    const auto grant = std::ranges::find_if(offered.plans, [](const auto& plan) { return !plan.required.empty(); });
    REQUIRE(grant != offered.plans.end());
    CHECK(retry.base_checks.contains(grant->robot_id));
    CHECK(retry.plans == offered.plans);
}

TEST_CASE("A new tentative grant can block an earlier space than the live obstacle", "[selective]") {
    SippFixture fleet({.nodes = {{"L", {-3, 0}}, {"M", {3, 0}}, {"N", {7, 0}},
                                 {"X", {0, -4}}, {"Y", {0, 4}}},
                       .edges = {{"xy", "X", "Y"}, {"lm", "L", "M"}, {"mn", "M", "N"}},
                       .sections = {{"first", {"xy"}, TrafficMode::SameDirection}}});
    fleet.set_path("R1", "X", {"xy"}, 0);
    fleet.set_path("R2", "L", {"lm", "mn"}, 0);
    fleet.add_idle("R3", "N", {7, 0});
    fleet.sample().status = MotionStatus::Waiting;
    fleet.snapshot.executions[1].surroundings->no_stop_areas.push_back(rectangle(2, -1, 4, 1));
    const auto held = compare_reviews(fleet);
    REQUIRE(held.base_dependencies->holds.contains("R2"));
    complete(fleet, held, NotIssued);
    fleet.advance(50ms);
    fleet.sample().status = MotionStatus::Ready;
    const auto released = compare_reviews(fleet);
    CHECK(released.base_checks == Checked{"R1", "R2"});
    CHECK(released.plans.front().base_end == 1);
    CHECK(released.plans.back().blocker == "R1");
}

TEST_CASE("Leaving a corridor changes the opposite queue even before a new follower State", "[selective]") {
    FlowFixture fleet;
    fleet.route("R1", 8, 11, 3);
    fleet.route("R2", 2, 0, 0);
    const auto first = compare_reviews(fleet);
    REQUIRE(first.plans.back().required.empty());
    complete(fleet, first, NotIssued);
    fleet.advance(4050ms);
    fleet.at_node(3);
    const auto free = compare_reviews(fleet);
    CHECK(free.base_checks.contains("R2"));
    CHECK_FALSE(free.plans.back().required.empty());
}

TEST_CASE("Frequent State events cannot postpone the periodic control check", "[selective]") {
    ReservationFixture fleet;
    auto first = compare_reviews(fleet);
    REQUIRE(first.review_at == 4200ms);
    complete(fleet, first, NotIssued);
    for (auto time : {4050ms, 4100ms, 4199ms}) {
        fleet.advance(time);
        auto unchanged = compare_reviews(fleet);
        CHECK(unchanged.review_at == 4200ms);
        CHECK(unchanged.base_checks.empty());
        complete(fleet, unchanged, NotIssued);
    }
    fleet.snapshot.now = 4200ms;
    CHECK(compare_reviews(fleet).review_at == 4400ms);
}

TEST_CASE("A fresh request at a blocked node is distinct from a replay of the same request", "[selective]") {
    auto fleet = waiting_fleet();
    auto& request = *fleet.snapshot.executions[1].observation;
    request.extension_requested = true;
    for (auto time : {4050ms, 4100ms}) {
        fleet.snapshot.now = time;
        request.observed_at = time;
        ++request.sequence;
        auto event = compare_reviews(fleet);
        CHECK(event.base_checks == Checked{"R2"});
        complete(fleet, event, NotIssued);
        CHECK(compare_reviews(fleet).base_checks.empty());
    }
}

TEST_CASE("Separate full and selective cycles preserve rights and the queue after partial acceptance", "[selective]") {
    auto selective = selective_fleet(10);
    auto full = selective;
    auto reference = periodic;
    reference.review_mode = BaseReviewMode::Full;
    for (int step = 0; step < 5; ++step) {
        CAPTURE(step);
        for (auto* fleet : {&selective, &full}) {
            if (step == 1) {
                fleet->advance(4050ms);
                fleet->at_node(1);
                auto& independent = *fleet->snapshot.executions[3].observation;
                ++independent.sequence;
                independent.observed_at = fleet->snapshot.now;
                independent.extension_requested = true;
            }
            if (step == 2) fleet->snapshot.executions[1].base_end = 2;
            if (step == 3) fleet->snapshot.executions[3].rejected_extension_id = "cmd";
            if (step == 4) fleet->snapshot.executions[3].rejected_extension_id.reset();
        }
        const auto a = select_base(selective, periodic);
        const auto b = select_base(full, reference);
        CHECK(a.plans == b.plans);
        CHECK(a.flow == b.flow);
        CHECK(a.waiting.dependencies == b.waiting.dependencies);
        CHECK(a.review_at == b.review_at);
        for (auto* fleet : {&selective, &full}) {
            const auto& result = fleet == &selective ? a : b;
            auto batch = responses(result, NotIssued);
            if (step == 1) {
                auto& commands = *batch.commands;
                REQUIRE(commands.size() == 2);
                for (const auto& plan : result.plans) {
                    if (plan.robot_id == "R2") commands.at("R2") = receipt_for(plan, Accepted);
                    if (plan.robot_id == "R4") commands.at("R4") = receipt_for(plan, Unknown);
                }
            }
            complete(*fleet, result, batch);
        }
        CHECK(selective.state.reservations == full.state.reservations);
        CHECK(selective.state.flow == full.state.flow);
        CHECK(selective.state.commands == full.state.commands);
        CHECK(selective.state.queue == full.state.queue);
        CHECK(selective.state.observations == full.state.observations);
    }
}

// На следующем узле остаётся 3 м. До отдельного запроса оба робота ещё вне порога.
constexpr AdmissionOptions by_node{.horizon = BaseHorizon{8., 2.}};

SippFixture assigned_roads() {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {3, 0}}, {"C", {6, 0}}, {"D", {9, 0}},
                                {"W", {0, 8}}, {"X", {3, 8}}, {"Y", {6, 8}}, {"Z", {9, 8}}},
                       .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"},
                                 {"wx", "W", "X"}, {"xy", "X", "Y"}, {"yz", "Y", "Z"}}});
    fleet.set_path("R1", "A", {"ab", "bc", "cd"}, 2);
    fleet.set_path("R2", "W", {"wx", "xy"}, 2);
    request_move(fleet, "R1", "D");
    request_move(fleet, "R2", "Z");
    return fleet;
}

TEST_CASE("A repeated mission preserves the separate checks of the issued path and the PBS suffix", "[selective]") {
    auto fleet = assigned_roads();
    const auto first = compare_reviews(fleet, by_node);
    REQUIRE(first.base_checks == Checked{"R1", "R2"});
    REQUIRE(first.plans.at(0).required.empty());
    REQUIRE(first.plans.at(1).required.empty());
    complete(fleet, first, NotIssued);
    const auto& table = fleet.state.base_dependencies.value();
    REQUIRE(table.holds.contains("R2"));
    REQUIRE(table.trial_holds.contains("R2"));
    CHECK(table.holds.at("R2").edges == std::vector<std::string>{"wx", "xy"});
    CHECK(table.trial_holds.at("R2").edges == std::vector<std::string>{"wx", "xy", "yz"});
    CHECK(fleet.state.reservations.robots.at("R2").route->edges == std::vector<std::string>{"wx", "xy"});

    fleet.advance(20ms);
    for (auto& job : fleet.snapshot.movements) job.timing->latest_arrival += 20ms;
    const auto repeated = compare_reviews(fleet, by_node);
    CHECK(repeated.base_checks.empty());
    complete(fleet, repeated, NotIssued);
    fleet.advance(40ms);
    fleet.sample().extension_requested = true;
    const auto next = compare_reviews(fleet, by_node);
    CHECK(next.base_checks == Checked{"R1"});
    CHECK(next.plans.at(0).decision == Decision::Extend);
    CHECK(next.plans.at(0).base_end == 3);
    CHECK(next.plans.at(1).required.empty());
    complete(fleet, next, NotIssued);
    CHECK_FALSE(fleet.state.base_dependencies->holds.contains("R1"));
    CHECK_FALSE(fleet.state.base_dependencies->trial_holds.contains("R1"));
    CHECK(compare_reviews(fleet, by_node).base_checks == Checked{"R1"});
}

TEST_CASE("Rechecking assigned traffic uses the effective request, episode and joint restrictions", "[selective]") {
    auto fleet = assigned_roads();
    complete(fleet, compare_reviews(fleet, by_node), NotIssued);
    auto& job = fleet.snapshot.movements.front();
    SECTION("same destination in another mission") { job.request_id = "next"; }
    SECTION("pinned entrance") { job.arrival_node_id = "D"; }
    SECTION("higher priority") { job.priority = MissionPriority::High; }
    SECTION("access revoked and restored between observations") { ++fleet.robot().revision; }
    SECTION("request removed") { fleet.snapshot.movements.erase(fleet.snapshot.movements.begin()); }
    SECTION("a newly occupied target") { fleet.add_idle("R4", "D", {9, 0}); }
    SECTION("a changed previous stop in the coordinated schedule") {
        auto& move = fleet.state.base_dependencies->trial_holds.at("R1").movement;
        REQUIRE(move);
        move->waits.push_back(0);
    }
    SECTION("an earlier ceiling has been lifted") {
        fleet.state.base_dependencies->trial_holds.at("R1").ceiling = FlowLimit{2, 2, FlowReason::PassageOrder, "R4"};
    }
    const auto checked = compare_reviews(fleet, by_node);
    CHECK(checked.base_checks == Checked{"R1"});
}

TEST_CASE("A missing check of a proposed suffix invalidates the dependency table", "[selective]") {
    auto fleet = assigned_roads();
    complete(fleet, compare_reviews(fleet, by_node), NotIssued);
    REQUIRE(fleet.state.base_dependencies->trial_holds.erase("R2") == 1);
    CHECK(compare_reviews(fleet, by_node).base_checks == Checked{"R1", "R2"});
}

TEST_CASE("An unassigned suffix is only a forecast when Control restricts the execution", "[selective]") {
    auto fleet = assigned_roads();
    fleet.snapshot.movements.clear();
    fleet.sample().extension_requested = true;
    fleet.execution().extension_access = ExtensionAccess::ProtectOnly;
    const auto held = compare_reviews(fleet, by_node);
    CHECK(held.plans.at(0).base_end == 2);
    CHECK(held.plans.at(0).required.empty());
    CHECK(held.reservations.robots.at("R1").route->base_end == 2);
    complete(fleet, held, NotIssued);
    fleet.execution().extension_access = ExtensionAccess::Allowed;
    const auto restored = compare_reviews(fleet, by_node);
    CHECK(restored.base_checks == Checked{"R1"});
    CHECK(restored.plans.at(0).decision == Decision::Extend);
    CHECK(restored.plans.at(0).base_end == 3);
}

} // namespace
} // namespace traffic_planning_core::test
