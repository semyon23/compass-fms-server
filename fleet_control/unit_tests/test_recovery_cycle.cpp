#include "RecoveryFixture.hpp"
#include "fleet/RecoveryCycle.hpp"

#include <deque>
#include <string>

namespace fleet_control::planning::assignment_test {
namespace {

using namespace recovery_fixture;
using dispatch::RecoveryFault;
using dispatch::RecoveryInput;
using dispatch::SnapshotResult;
using dispatch::Reply;

Mission job_document() {
    Mission job;
    job.id = "M";
    job.map_id = "floor";
    job.robot_id = "R6";
    job.created_at_ms = 10000;
    job.steps.push_back({"C"});
    job.step_states.resize(1);
    job.state = "ASSIGNED";
    return job;
}

struct RecoveryHarness {
    Trip trip;
    MapPlanningContext& map = trip.restored;
    Mission job = job_document();
    std::deque<Reply<SnapshotResult>> reads;
    std::deque<Reply<bool>> closes;
    std::vector<std::uint64_t> published;
    std::vector<std::string> confirmed;
    std::vector<RecoveryFault> failures;
    std::optional<std::string> assigned{"M"};
    std::vector<std::string> requeued;
    dispatch::CommandChannel channel{{}, {}};
    dispatch::RecoveryCycle cycle{
        {
            [this](runtime::Update action) { action(map); return true; },
            [this] { return trip.settings.clock; }, 500ms,
            [this](const std::string&) -> dispatch::ExpectedAssignment { return assigned; },
            [this](const Mission& current, const auto&) -> std::optional<RecoveryInput> {
                return RecoveryInput{current, trip.job, {}};
            },
            [this](const auto&, std::uint64_t version, const std::string& command) {
                published.push_back(version);
                confirmed.push_back(command);
                return true;
            },
            [this](const auto&, RecoveryFault error) { failures.push_back(error); },
            [this](const Mission& current) { requeued.push_back(current.id); return true; }
        },
        {
            [this](dispatch::RecoveryQuery, Reply<SnapshotResult> reply) { reads.push_back(std::move(reply)); },
            [this](dispatch::Closure request, api::MissionStatus final, Reply<bool> reply) {
                CHECK(request.mission_id() == final.mission_id());
                CHECK(request.dispatch_final_version() == trip.cp.checkpoint_version());
                closes.push_back(std::move(reply));
            }
        }, channel
    };

    void begin(Cause cause = Cause::Restart, std::string instance = "dispatch-1") {
        const std::array robots{std::string{"R6"}};
        cycle.restart(map, instance, robots, cause).value();
        cycle.refresh(map);
    }

    dispatch::RecoverySnapshot snapshot() const {
        dispatch::ExecutionRead read;
        read.commands = trip.rows;
        read.document = job;
        read.checkpoint = trip.cp;
        if (dispatch::live_request(trip.cp, trip.inventory.instance_id())) read.live = trip.live;
        return {trip.inventory, {{"R6", std::move(read)}}};
    }

    void state() {
        (void)map.observe(trip.state, trip.settings.clock, 500ms);
        cycle.observed(map, trip.state);
    }

    void apply() {
        CHECK_FALSE(trip.review_for(map));
        cycle.reviewed(map);
    }
};

TEST_CASE("A restart waits for both sources and a successful review before publishing execution") {
    RecoveryHarness s;
    s.begin();
    SECTION("State before reads") {
        s.state();
        CHECK(s.map.recovering("R6"));
        s.reads.front()(s.snapshot());
    }
    SECTION("reads before State") {
        s.reads.front()(s.snapshot());
        CHECK(s.map.recovering("R6"));
        s.state();
    }
    CHECK(s.published.empty());
    REQUIRE(s.map.recovering("R6"));
    s.apply();
    REQUIRE(s.map.binding("R6"));
    CHECK(s.map.state().observations.at("R6").visit == 1);
    CHECK_FALSE(s.cycle.pending("R6"));
    CHECK(s.published == std::vector<std::uint64_t>{0});
    CHECK(s.confirmed == std::vector<std::string>{"start"});
    s.cycle.reviewed(s.map);
    CHECK(s.published.size() == 1);
}

TEST_CASE("Losing the mission stream invalidates discovery and its late reply") {
    RecoveryHarness s;
    s.begin();
    s.cycle.disconnect(s.map);
    s.reads.front()(s.snapshot());
    s.state();
    CHECK_FALSE(s.map.inventory_ready());
    CHECK_FALSE(s.cycle.inventory());
    CHECK(s.published.empty());
    s.begin(Cause::StreamLost);
    s.reads.back()(s.snapshot());
    REQUIRE(s.map.inventory_ready());
    REQUIRE(s.cycle.inventory());
    CHECK(s.cycle.inventory()->revision() == s.trip.inventory.revision());
}

TEST_CASE("Recovery assessment counts transport time against the Dispatch inventory lifetime") {
    RecoveryHarness s;
    s.begin();
    s.trip.settings.clock.elapsed += 2500ms;
    s.reads.front()(s.snapshot());
    REQUIRE(s.cycle.inventory());
    s.trip.settings.clock.elapsed += 500ms;
    CHECK_FALSE(s.cycle.inventory());
}

TEST_CASE("Recovery assessment requires an unrestricted execution with the same attempt") {
    RecoveryHarness s;
    auto& inventory = s.trip.inventory;
    REQUIRE(dispatch::confirms_active(inventory, "R6", "M", 0));
    CHECK_FALSE(dispatch::confirms_active(inventory, "R6", "M", 1));
    CHECK_FALSE(dispatch::confirms_active(inventory, "R7", "M", 0));
    CHECK_FALSE(dispatch::confirms_active(inventory, "R6", "other", 0));
    SECTION("uncertain") { inventory.mutable_missions(0)->set_uncertain(true); }
    SECTION("restricted") { inventory.mutable_live_restrictions()->add_robots("R6"); }
    SECTION("no restrictions record") { inventory.clear_live_restrictions(); }
    SECTION("robot no longer occupied") { inventory.clear_blocked_robots(); }
    SECTION("conflicting ownership") { inventory.add_missions()->set_robot_id("R6"); }
    CHECK_FALSE(dispatch::confirms_active(inventory, "R6", "M", 0));
}

TEST_CASE("Late read after a new Dispatch session cannot restore the old route") {
    RecoveryHarness s;
    s.begin();
    s.begin(Cause::Restart, "dispatch-2");
    REQUIRE(s.reads.size() == 2);
    s.reads.at(0)(s.snapshot());
    s.reads.at(1)(s.snapshot());
    s.state();
    CHECK(s.map.recovering("R6"));
    REQUIRE_FALSE(s.failures.empty());
    CHECK(s.failures.back() == RecoveryFault::ChangedSnapshot);
    CHECK(s.published.empty());
}

TEST_CASE("Failed reads keep the unknown area protected until a new snapshot") {
    RecoveryHarness s;
    s.begin();
    s.state();
    s.cycle.refresh(s.map);
    REQUIRE(s.reads.size() == 1);
    s.reads.front()(std::unexpected(RecoveryFault::StorageUnavailable));
    CHECK(s.map.state().reservations.robots.at("R6").unbounded);
    s.cycle.refresh(s.map);
    REQUIRE(s.reads.size() == 2);
    s.reads.front()(s.snapshot());
    CHECK(s.map.recovering("R6"));
    s.reads.back()(s.snapshot());
    s.apply();
    CHECK_FALSE(s.cycle.pending("R6"));
}

TEST_CASE("A storage or subscription outage requires new State without forcing a robot reconnect") {
    RecoveryHarness s;
    s.begin();
    s.state();
    s.reads.back()(s.snapshot());
    s.apply();
    s.published.clear();
    auto cause = Cause::StorageLost;
    SECTION("database") {}
    SECTION("stream") { cause = Cause::StreamLost; }
    s.begin(cause);
    s.state();
    s.reads.back()(s.snapshot());
    REQUIRE_FALSE(s.failures.empty());
    CHECK(s.failures.back() == RecoveryFault::StaleState);
    CHECK(s.map.recovering("R6"));
    ++s.trip.state.stamp.header_id;
    s.state();
    s.apply();
    CHECK_FALSE(s.cycle.pending("R6"));
}

TEST_CASE("A robot disconnect cannot be cleared with another header of the old session") {
    RecoveryHarness s;
    s.begin();
    s.state();
    s.reads.back()(s.snapshot());
    s.apply();
    s.cycle.interrupt(s.map, "R6").value();
    SECTION("robot only") { s.cycle.refresh(s.map); }
    SECTION("storage fails during reconnection") { s.begin(Cause::StorageLost); }
    ++s.trip.state.stamp.header_id;
    s.state();
    s.reads.back()(s.snapshot());
    CHECK(s.map.recovering("R6"));
    REQUIRE_FALSE(s.failures.empty());
    CHECK(s.failures.back() == RecoveryFault::StaleState);
    ++s.trip.state.stamp.session.observation_epoch;
    s.trip.state.stamp.header_id = 1;
    s.state();
    s.apply();
    CHECK_FALSE(s.cycle.pending("R6"));
}

TEST_CASE("Incomplete authority cannot turn an assigned robot into a free one") {
    RecoveryHarness s;
    s.begin();
    auto snapshot = s.snapshot();
    SECTION("active catalog with no journal") {
        snapshot.robots.at("R6") = {};
        snapshot.inventory.clear_missions();
        snapshot.inventory.clear_blocked_robots();
    }
    SECTION("missing route proof in older service") { snapshot.robots.at("R6").checkpoint.clear_accepted_add(); }
    SECTION("assignment changed during the read") { s.assigned = "other"; }
    SECTION("another robot owns the assignment") { snapshot.robots.at("R6").document->robot_id = "R7"; }
    SECTION("operator pause") { snapshot.robots.at("R6").document->state = "PAUSED"; }
    SECTION("cancel still executing") { snapshot.robots.at("R6").document->state = "CANCELING"; }
    SECTION("old epoch in live mission") { snapshot.robots.at("R6").live->set_instance_id("old"); }
    s.reads.front()(std::move(snapshot));
    s.state();
    CHECK(s.map.recovering("R6"));
    CHECK_FALSE(s.failures.empty());
    CHECK(s.published.empty());
}

TEST_CASE("An unconfirmed extension is protected and can be verified by a later read") {
    RecoveryHarness s;
    s.trip.extend();
    s.trip.saved_update();
    s.begin();
    s.state();
    s.reads.back()(s.snapshot());
    s.apply();
    CHECK(s.cycle.pending("R6"));
    CHECK(s.published.empty());
    REQUIRE(s.map.state().reservations.robots.at("R6").route->pending);
    auto* progress = s.trip.cp.mutable_status()->mutable_steps(0)->mutable_move();
    progress->set_confirmed_revision(1);
    progress->set_waiting_for_release(false);
    *s.trip.live.mutable_mission() = s.trip.cp.executed_mission();
    *s.trip.live.mutable_status() = s.trip.cp.status();
    ++s.trip.state.stamp.header_id;
    s.trip.state.facts.order_update = 1;
    s.trip.state.facts.extension_requested = false;
    s.trip.state.facts.next_edge = snapshots::ReleasedEdge{"bc", 3};
    s.cycle.refresh(s.map);
    s.state();
    s.reads.back()(s.snapshot());
    s.apply();
    CHECK_FALSE(s.cycle.pending("R6"));
    CHECK(s.map.state().reservations.robots.at("R6").route->base_end == 2);
}

TEST_CASE("A scoped live receipt can confirm a saved extension before the next checkpoint") {
    RecoveryHarness s;
    s.trip.extend();
    s.trip.saved_update();
    *s.trip.live.mutable_mission() = s.trip.cp.executed_mission();
    *s.trip.live.mutable_status() = s.trip.cp.status();
    auto& progress = *s.trip.live.mutable_status()->mutable_steps(0)->mutable_move();
    progress.set_confirmed_revision(1);
    progress.set_waiting_for_release(false);
    s.trip.state.facts.order_update = 1;
    s.trip.state.facts.extension_requested = false;
    s.trip.state.facts.next_edge = snapshots::ReleasedEdge{"bc", 3};
    bool valid = false;
    SECTION("same granted extension") { valid = true; }
    SECTION("different attempt") { s.trip.live.set_add_attempt(5); }
    SECTION("route changed") { s.trip.live.mutable_mission()->mutable_nodes(0)->mutable_move()->clear_edges(); }
    SECTION("not confirmed by robot") { progress.set_confirmed_revision(0); }
    SECTION("unpublished") { s.trip.live.set_unpublished_revision(1); }
    s.begin();
    s.state();
    auto snapshot = s.snapshot();
    REQUIRE(snapshot.robots.at("R6").live);
    s.reads.front()(std::move(snapshot));
    if (valid) {
        s.apply();
        const auto& route = s.map.state().reservations.robots.at("R6").route;
        REQUIRE(route);
        CHECK(route->base_end == 2);
        CHECK_FALSE(route->pending);
        CHECK(s.confirmed == std::vector<std::string>{"extend"});
    } else {
        CHECK_FALSE(s.failures.empty());
        CHECK(s.published.empty());
    }
    CHECK(s.cycle.pending("R6") != valid);
}

TEST_CASE("A terminal checkpoint is closed only after the control document is durable") {
    RecoveryHarness s;
    s.trip.extend();
    s.trip.terminal(false);
    s.trip.cp.mutable_status()->mutable_finished_at()->set_seconds(21);
    s.begin();
    s.reads.front()(s.snapshot());
    s.state();
    CHECK(s.closes.empty());
    s.apply();
    REQUIRE(s.closes.size() == 1);
    CHECK(s.published == std::vector<std::uint64_t>{7});
    s.closes.front()(false);
    REQUIRE(s.map.binding("R6"));
    s.cycle.refresh(s.map);
    REQUIRE(s.closes.size() == 2);
    s.closes.front()(true);
    REQUIRE(s.map.binding("R6"));
    s.closes.back()(true);
    CHECK_FALSE(s.cycle.pending("R6"));
    CHECK_FALSE(s.map.binding("R6"));
    CHECK(s.published.size() == 1);
}

TEST_CASE("Recovery reads discover missing robots and reject an incompatible inventory") {
    Trip trip;
    dispatch::OpenJournal journal;
    *journal.add_commands() = trip.rows.front();
    dispatch::RecoveryQuery query{"floor", "dispatch-1", {}, true};
    SECTION("journal is the only source of the robot id") {
        auto result = dispatch::collect(query, trip.inventory, journal);
        REQUIRE(result);
        CHECK(result->robots.contains("R6"));
        query.map = "other";
        CHECK(dispatch::collect(query, trip.inventory, journal)->robots.empty());
        return;
    }
    SECTION("unknown area without an open command or a registered robot") { journal.clear_commands(); }
    SECTION("old server") { trip.inventory.clear_live_restrictions(); }
    SECTION("ambiguous owner") { trip.inventory.add_robots("R6"); }
    SECTION("unknown attempt") { trip.inventory.mutable_missions(0)->clear_add_attempt(); }
    SECTION("duplicate row") { *journal.add_commands() = trip.rows.front(); }
    CHECK_FALSE(dispatch::collect(query, trip.inventory, journal));
}

TEST_CASE("The recovery snapshot detects new rights without following journal writes on other maps") {
    Trip trip;
    const dispatch::RecoveryQuery query{"floor", "dispatch-1", {"R6"}, true};
    dispatch::OpenJournal journal;
    *journal.add_commands() = trip.rows.front();
    auto before = dispatch::collect(query, trip.inventory, journal).value();
    bool stable = false;
    SECTION("same lists but another Dispatch observation epoch") { trip.inventory.set_revision(3); }
    SECTION("new payload of a known command") { journal.mutable_commands(0)->mutable_command()->clear_request_proto(); }
    SECTION("a previously unknown robot") {
        auto* row = journal.add_commands()->mutable_command();
        row->set_command_id("other");
        row->set_mission_id("M2");
        row->set_robot_id("R7");
        row->set_map_id("floor");
        SECTION("another floor") { row->set_map_id("warehouse"); stable = true; }
        SECTION("same floor") {}
    }
    CHECK(dispatch::consistent(query, before, trip.inventory, journal) == stable);
}

TEST_CASE("An empty roster cannot bypass discovery of an active grant") {
    RecoveryHarness s;
    s.map.set_queue({{s.trip.job}, {}});
    s.cycle.restart(s.map, "dispatch-1", {}, Cause::Restart).value();
    CHECK_FALSE(s.map.needs_assignment());
    s.cycle.refresh(s.map);
    s.reads.at(0)(s.snapshot());
    REQUIRE(s.map.recovering("R6"));
    CHECK_FALSE(s.map.needs_assignment());
    s.state();
    s.apply();
    REQUIRE(s.map.binding("R6"));
    CHECK_FALSE(s.cycle.pending("R6"));
}

TEST_CASE("A failed refresh cannot leave an older read available for a late State") {
    RecoveryHarness s;
    s.begin();
    s.reads.at(0)(s.snapshot());
    s.cycle.refresh(s.map);
    s.reads.at(1)(std::unexpected(RecoveryFault::DispatchUnavailable));
    s.state();
    CHECK(s.map.recovering("R6"));
    CHECK_FALSE(s.map.binding("R6"));
    s.cycle.refresh(s.map);
    REQUIRE(s.reads.size() == 3);
    s.reads.back()(s.snapshot());
    s.apply();
    CHECK_FALSE(s.cycle.pending("R6"));
}

TEST_CASE("A closed order restores only the verified direction of arrival") {
    RecoveryHarness s;
    s.assigned.reset();
    s.trip.terminal(true);
    s.trip.state.stamp.registration = "serial";
    s.begin();
    auto snapshot = s.snapshot();
    auto& read = snapshot.robots.at("R6");
    read = {};
    read.previous = dispatch::PreviousVisit{{"floor", "C", 100, {}, "M", "serial", "map", 7}, s.trip.cp};
    bool known = false;
    SECTION("same final grant") { known = true; }
    SECTION("other registration") { read.previous->visit.registration = "other"; }
    SECTION("other map version") { ++read.previous->visit.map_version; }
    SECTION("different order") { s.trip.state.facts.order_id = "other"; }
    SECTION("different update") { ++s.trip.state.facts.order_update; }
    SECTION("different visit") { s.trip.state.facts.node_sequence = 0; }
    SECTION("wrong approach") {
        read.previous->final.mutable_executed_mission()->mutable_nodes(0)->mutable_move()->mutable_edges(1)->set_edge_id("ab");
    }
    s.state();
    s.reads.front()(std::move(snapshot));
    s.apply();
    REQUIRE_FALSE(s.cycle.pending("R6"));
    CHECK_FALSE(s.map.binding("R6"));
    const auto work = s.map.begin(s.trip.settings).value();
    CHECK(work->inputs.traffic.executions.empty());
    const auto& incoming = work->inputs.traffic.robots.at(0).incoming_edge_id;
    if (known) CHECK(incoming == "bc");
    else CHECK_FALSE(incoming);
}

TEST_CASE("Only a verified cold restart can requeue an assignment before the first send") {
    RecoveryHarness s;
    s.trip.terminal(true);
    s.trip.state.stamp.registration = "serial";
    s.begin();
    auto snapshot = s.snapshot();
    auto& read = snapshot.robots.at("R6");
    read = {};
    s.job.trace.registration = "serial";
    s.job.trace.map_version = 7;
    read.unissued = s.job;
    bool safe = false;
    SECTION("no command and no execution") { safe = true; }
    SECTION("missing proof") { read.unissued.reset(); }
    SECTION("a command exists") { read.commands = s.trip.rows; }
    SECTION("mission has started") { read.unissued->started_at_ms = 42; }
    SECTION("previous send uncertain") { read.unissued->trace.command = {{"outcome", "ORDER_UNKNOWN"}}; }
    SECTION("different robot") { read.unissued->robot_id = "R7"; }
    SECTION("changed registration") { read.unissued->trace.registration = "other"; }
    SECTION("robot is moving") { s.trip.state.facts.driving = true; }
    s.state();
    s.reads.front()(std::move(snapshot));
    CHECK(s.requeued.empty());
    if (safe) {
        s.apply();
        s.cycle.reviewed(s.map);
        CHECK(s.requeued == std::vector<std::string>{"M"});
    } else {
        CHECK_FALSE(s.failures.empty());
        CHECK(s.requeued.empty());
    }
    CHECK(s.cycle.pending("R6") != safe);
}

TEST_CASE("A parked robot needs an empty journal, an idle State and no Dispatch owner") {
    RecoveryHarness s;
    s.assigned.reset();
    s.begin();
    auto snapshot = s.snapshot();
    snapshot.robots.at("R6") = {};
    snapshot.inventory.clear_missions();
    snapshot.inventory.clear_blocked_robots();
    s.trip.state = fixture::reading();
    s.trip.state.stamp.received_at = s.trip.settings.clock.wall;
    bool parked = false;
    SECTION("all sources agree") { parked = true; }
    SECTION("the robot is still driving") { s.trip.state.facts.driving = true; }
    SECTION("Dispatch has a restriction") { snapshot.inventory.mutable_live_restrictions()->add_robots("R6"); }
    s.state();
    s.reads.front()(std::move(snapshot));
    if (parked) s.apply();
    CHECK(s.cycle.pending("R6") != parked);
    CHECK(s.map.recovering("R6") != parked);
    CHECK(s.published.empty());
}

TEST_CASE("An old indexed grant is checked against the exact saved map and original order") {
    Trip trip;
    auto& row = *trip.rows.front().mutable_command();
    auto job = job_document();
    auto add = wire::AddMissionRequest{};
    REQUIRE(add.ParseFromString(row.request_proto()));
    add.mutable_mission()->mutable_nodes(0)->mutable_move()->set_released_nodes(1);
    row.set_request_proto(add.SerializeAsString());
    nlohmann::json snapshot{
        {"version", 1}, {"attempt", 0}, {"mission", mission_json(job)}, {"mapVersion", 7},
        {"routes", {{"A", "B", "C"}}}, {"edges", nlohmann::json::array({nlohmann::json::array({"ab", "bc"})})},
        {"protectedBase", {{"robot", "R6"}, {"map", "floor"}, {"key", "M/0/s0"}, {"version", 7},
                           {"nodes", {0}}, {"edges", nlohmann::json::array()}, {"reached", 0}}}
    };
    dispatch::journal::LegacyLayout layout{original, {"A", "B", "C"}, {"ab", "bc"}, 60s, .1};
    bool valid = false;
    SECTION("compatible legacy command") { valid = true; }
    SECTION("old map index points to a different node") { std::swap(layout.nodes[0], layout.nodes[1]); }
    SECTION("different customer mission") { snapshot["mission"]["steps"][0]["nodeId"] = "B"; }
    SECTION("unknown version") { snapshot["version"] = 2; }
    SECTION("cancel before transmission is ambiguous") { snapshot["cancelBeforeAdd"] = true; }
    row.set_recovery_json(snapshot.dump());
    const auto request = row.request_proto();
    REQUIRE(dispatch::journal::normalize_legacy(trip.rows, job, trip.restored.environment(), &layout) == valid);
    if (!valid) return;
    auto history = dispatch::journal::replay(trip.restored.environment(), trip.job, trip.rows);
    REQUIRE(history);
    CHECK(history->latest.issued.route.base_end == 0);
    CHECK(history->accepted.SerializeAsString() == request);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
