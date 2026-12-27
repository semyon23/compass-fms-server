#include <catch2/catch_test_macros.hpp>

#include <limits>

#include "missions/ExtensionCommand.hpp"
#include "missions/DispatchCheck.hpp"
#include "missions/ExtensionSchedule.hpp"

namespace {

namespace dp = fms::dispatch::v1;
namespace fm = fms::v1;

fm::MoveProgress progress(
    std::uint32_t revision = 0,
    std::uint32_t confirmed = 0,
    std::uint32_t released = 2) {

    fm::MoveProgress result;
    result.set_revision(revision);
    result.set_confirmed_revision(confirmed);
    result.set_released_nodes(released);
    result.set_total_nodes(5);
    return result;
}

dp::ExtendMissionRequest request() {
    dp::ExtendMissionRequest r;
    r.set_mission_id("mission-1");
    r.set_move_node_id("s0");
    r.set_revision(1);
    r.set_released_nodes(4);
    return r;
}

} // namespace

TEST_CASE("A retry does not hold up the next ready extension", "[extension-schedule]") {
    using namespace std::chrono_literals;
    const ExtensionSchedule::Time now{};
    ExtensionSchedule schedule;

    REQUIRE(schedule.schedule("first", now));
    REQUIRE(schedule.schedule("second", now));
    REQUIRE(schedule.take_ready(now) == "first");

    // У первой команды потерялось подтверждение. Готовая вторая
    // выбирается в тот же момент, отложенная — по своему сроку.
    REQUIRE(schedule.schedule("first", now + 500ms));
    CHECK(schedule.take_ready(now) == "second");
    CHECK_FALSE(schedule.take_ready(now));
    CHECK(schedule.next_due() == now + 500ms);
    CHECK_FALSE(schedule.take_ready(now + 499ms));
    CHECK(schedule.take_ready(now + 500ms) == "first");
    CHECK(schedule.next_due() == ExtensionSchedule::Time::max());
}

TEST_CASE("Extension wakeups coalesce and cancelled work stays out of the queue", "[extension-schedule]") {
    using namespace std::chrono_literals;
    const ExtensionSchedule::Time now{};
    ExtensionSchedule schedule;

    REQUIRE(schedule.schedule("pending", now + 500ms));
    CHECK_FALSE(schedule.schedule("pending", now + 1s));
    REQUIRE(schedule.schedule("pending", now));
    CHECK_FALSE(schedule.schedule("pending", now));
    CHECK(schedule.take_ready(now) == "pending");
    CHECK_FALSE(schedule.take_ready(now + 1s));

    REQUIRE(schedule.schedule("removed", now));
    REQUIRE(schedule.schedule("next", now + 2ms));
    schedule.cancel("removed");
    CHECK(schedule.next_due() == now + 2ms);
    CHECK(schedule.take_ready(now + 2ms) == "next");
    CHECK_FALSE(schedule.take_ready(now + 1s));
}

TEST_CASE("Grant timing separates route checks, queue, journal and dispatch", "[grant-timing]") {
    using namespace traffic;
    const auto at = [](auto us) { return GrantTime{std::chrono::microseconds{us}}; };
    const auto command_request = request();
    ExtensionCommand command(command_request, progress(),
        GrantTiming{{GrantKind::Extension, at(600), at(700), 123456, 25,
                     GrantBlockSample{at(100), at(500)}, 1}, at(710), 4});

    auto first = command.begin_timing(at(1000));
    REQUIRE(first);
    first->journal_started = at(1100);
    first->journal_finished = at(1400);
    const auto failure = first->durations(at(1400));
    CHECK(failure.journal_us == 300);
    CHECK(failure.recheck_us == -1);
    CHECK(failure.rpc_us == -1);

    // Потеря ACK журнала. Команда и исходная отметка решения сохраняются.
    auto retry = command.begin_timing(at(2000));
    REQUIRE(retry);
    retry->journal_started = at(2060);
    retry->journal_finished = at(2080);
    retry->rpc_started = at(2100);
    const auto times = retry->durations(at(2190));

    CHECK(retry->command.attempts == 2);
    CHECK(retry->command.tracked_extensions == 4);
    CHECK(retry->command.decision.ready_unix_us == 123456);
    CHECK(command.request().SerializeAsString() == command_request.SerializeAsString());
    CHECK(times.planning_us == 100);
    CHECK(times.enqueue_us == 10);
    CHECK(times.command_age_us == 1290);
    CHECK(times.precheck_us == 60);
    CHECK(times.journal_us == 20);
    CHECK(times.recheck_us == 20);
    CHECK(times.rpc_us == 90);
    CHECK(times.ready_to_end_us == 1490);
    CHECK(times.observed_block_us == 400);
    CHECK(times.last_denial_to_ready_us == 200);
}

TEST_CASE("Dispatch diagnostics identify only a unique passage claimant", "[grant-check]") {
    using namespace traffic;
    TrafficPassages claims;
    const auto issue = [&] { return DispatchCheck::passage("tail_stop", claims, "map", "P", "self"); };
    CHECK(DispatchCheck{}.ready());
    claims.add("map", "P", "self", TrafficPassages::Part::Retained);
    CHECK(issue().owner.empty());
    claims.add("map", "P", "peer", TrafficPassages::Part::UnreleasedTail);
    CHECK_FALSE(issue().ready());
    CHECK(issue().resource == "P");
    CHECK(issue().owner == "peer");
    claims.add("map", "P", "another", TrafficPassages::Part::Retained);
    CHECK(issue().owner.empty());

    TrafficPassages two;
    two.add("map", "P", "first", TrafficPassages::Part::Retained);
    two.add("map", "P", "second", TrafficPassages::Part::Retained);
    CHECK(DispatchCheck::passage("tail_stop", two, "map", "P", "self").owner.empty());
}

TEST_CASE("Repeated dispatch checks keep the command and its original attempt count", "[grant-check]") {
    using namespace traffic;
    const auto sent = request();
    ExtensionCommand command(sent, progress(), GrantTiming{});
    DispatchCheck issue{"exit", "P", "peer"};
    auto& trace = command.dispatch_trace;
    for (unsigned attempt = 1; attempt <= 10; ++attempt) {
        const auto timing = command.begin_timing(GrantTime{});
        REQUIRE(timing);
        CHECK(timing->command.attempts == attempt);
        CHECK(trace.observe("before_journal", issue) == (attempt == 1));
    }
    CHECK(trace.observe("after_journal", issue));
    issue.owner = "other";
    CHECK(trace.observe("after_journal", issue));
    issue.resource = "Q";
    CHECK(trace.observe("after_journal", issue));
    CHECK_FALSE(trace.observe("after_journal", issue));
    trace.rpc_started();
    CHECK(trace.observe("after_journal", issue));
    CHECK(command.state() == ExtensionCommand::State::DispatchPending);
    CHECK(command.request().SerializeAsString() == sent.SerializeAsString());
    const auto last = command.begin_timing(GrantTime{});
    REQUIRE(last);
    CHECK(last->command.attempts == 11);
}

TEST_CASE("Grant timing drops denial observations on changes of position or attempt", "[grant-timing]") {
    using namespace traffic;
    const auto at = [](auto us) { return GrantTime{std::chrono::microseconds{us}}; };
    GrantBlockWindow window;
    GrantWait::Position position{0, 1, 1};
    window.observe(position, true);
    CHECK_FALSE(window.sample());
    window.denied(at(10));
    window.observe(position, true);
    window.denied(at(25));
    REQUIRE(window.sample());
    CHECK(window.sample()->first_denial == at(10));
    CHECK(window.sample()->last_denial == at(25));

    SECTION("arrival at another node") { ++position.node_index; }
    SECTION("new move attempt") { ++position.attempt; }
    SECTION("next step") { ++position.step; }
    window.observe(position, true);
    CHECK_FALSE(window.sample());

    window.denied(at(50));
    window.observe(position, false);
    CHECK_FALSE(window.sample());
}

TEST_CASE(
    "extension: dispatch acceptance is not robot confirmation",
    "[extension-command]") {

    ExtensionCommand c(request(), progress());

    CHECK(c.state() ==
          ExtensionCommand::State::DispatchPending);

    c.observe(progress(1, 0, 4));

    CHECK(c.state() ==
          ExtensionCommand::State::RobotPending);

    c.observe(progress(1, 1, 4));

    CHECK(c.state() ==
          ExtensionCommand::State::Confirmed);
}

TEST_CASE(
    "extension: lost reply preserves exact request",
    "[extension-command]") {

    const auto original = request();
    ExtensionCommand c(original, progress());

    // Отсутствие ответа не меняет состояние или команду.
    CHECK(c.request().SerializeAsString() ==
          original.SerializeAsString());

    c.observe(progress());

    CHECK(c.state() ==
          ExtensionCommand::State::DispatchPending);
    CHECK(c.request().SerializeAsString() ==
          original.SerializeAsString());

    c.observe(progress(1, 0, 4));

    CHECK(c.state() ==
          ExtensionCommand::State::RobotPending);
}

TEST_CASE(
    "extension: stream can confirm before RPC reply",
    "[extension-command]") {

    ExtensionCommand c(request(), progress());

    c.observe(progress(1, 1, 4));
    c.observe(progress(1, 0, 4));
    c.block("late RPC error");

    CHECK(c.state() ==
          ExtensionCommand::State::Confirmed);
}

TEST_CASE(
    "extension: old progress cannot undo dispatch acceptance",
    "[extension-command]") {

    ExtensionCommand c(request(), progress());

    c.observe(progress(1, 0, 4));
    c.observe(progress());

    CHECK(c.state() ==
          ExtensionCommand::State::RobotPending);
}

TEST_CASE(
    "extension: rejection blocks further changes",
    "[extension-command]") {

    ExtensionCommand c(request(), progress());

    auto rejected = progress(1, 0, 4);
    rejected.set_update_rejected("orderValidation");
    c.observe(rejected);

    CHECK(c.state() ==
          ExtensionCommand::State::Blocked);
    CHECK(c.reason() == "orderValidation");

    c.observe(progress(1, 1, 4));

    CHECK(c.state() ==
          ExtensionCommand::State::Blocked);
}

TEST_CASE(
    "extension: conflicting progress blocks command",
    "[extension-command]") {

    ExtensionCommand c(request(), progress());
    auto p = progress(1, 0, 4);

    SECTION("other revision") {
        p.set_revision(2);
    }
    SECTION("other base") {
        p.set_released_nodes(5);
    }
    SECTION("other route size") {
        p.set_total_nodes(6);
    }
    SECTION("impossible confirmation") {
        p.set_confirmed_revision(2);
    }

    c.observe(p);

    CHECK(c.state() ==
          ExtensionCommand::State::Blocked);
    CHECK_FALSE(c.reason().empty());
}

TEST_CASE(
    "extension: previous command must be confirmed",
    "[extension-command]") {

    auto r = request();
    auto p = progress();

    SECTION("pending previous") {
        p.set_revision(1);
        r.set_revision(2);
    }
    SECTION("previous rejection") {
        p.set_update_rejected("rejected");
    }
    SECTION("missing identity") {
        r.clear_mission_id();
    }
    SECTION("missing step") {
        r.clear_move_node_id();
    }
    SECTION("skipped revision") {
        r.set_revision(2);
    }
    SECTION("no increase") {
        r.set_released_nodes(2);
    }
    SECTION("outside route") {
        r.set_released_nodes(6);
    }
    SECTION("tail replacement") {
        r.mutable_replace_tail();
    }
    SECTION("missing released nodes") {
        r.clear_released_nodes();
    }
    SECTION("invalid previous base") {
        p.set_released_nodes(0);
    }
    SECTION("revision overflow") {
        p.set_revision(
            std::numeric_limits<std::uint32_t>::max());
        p.set_confirmed_revision(p.revision());
        r.set_revision(0);
    }

    CHECK_THROWS_AS(
        ExtensionCommand(r, p),
        std::invalid_argument);
}

TEST_CASE("extension: tail update follows the new geometry", "[extension-command]") {
    auto saved = request();
    auto at_boundary = progress();
    at_boundary.set_last_node_index(1);
    at_boundary.set_waiting_for_release(true);
    auto* tail = saved.mutable_replace_tail();
    tail->set_from_index(1);
    tail->add_nodes()->set_node_id("D");
    tail->add_nodes()->set_node_id("C");
    tail->add_edges()->set_edge_id("BD");
    tail->add_edges()->set_edge_id("DC");

    std::uint32_t released = 4;
    SECTION("a tail-only change keeps the existing grant") {
        saved.clear_released_nodes();
        released = 2;
    }
    SECTION("the robot has not reached the last issued node") {
        at_boundary.set_last_node_index(0);
        CHECK_THROWS_AS(ExtensionCommand(saved, at_boundary), std::invalid_argument);
        return;
    }
    SECTION("an update cannot remove an issued node") {
        tail->set_from_index(0);
        CHECK_THROWS_AS(ExtensionCommand(saved, at_boundary), std::invalid_argument);
        return;
    }

    ExtensionCommand cmd(saved, at_boundary);
    cmd.observe(at_boundary);
    CHECK(cmd.state() == ExtensionCommand::State::DispatchPending);
    CHECK(cmd.request().SerializeAsString() == saved.SerializeAsString());
    auto next = progress(1, 0, released);
    next.set_total_nodes(4); // Точка стыка остаётся под индексом 1, за ней два узла.
    cmd.observe(next);
    CHECK(cmd.state() == ExtensionCommand::State::RobotPending);
    next.set_confirmed_revision(1);
    cmd.observe(next);
    CHECK(cmd.state() == ExtensionCommand::State::Confirmed);
}

TEST_CASE("A detour becomes the displayed route after robot confirmation", "[solo-detour]") {
    auto saved = request();
    auto previous = progress();
    previous.set_last_node_index(1);
    previous.set_waiting_for_release(true);
    auto* tail = saved.mutable_replace_tail();
    tail->set_from_index(1);
    tail->add_nodes()->set_node_id("D");
    tail->add_nodes()->set_node_id("C");
    tail->add_edges()->set_edge_id("BD");
    tail->add_edges()->set_edge_id("DC");
    ExtensionCommand command(saved, previous);

    std::vector<std::string> nodes{"A", "B", "X", "Y", "C"};
    std::vector<std::string> edges{"AB", "BX", "XY", "YC"};
    auto applied = progress(1, 0, 4);
    applied.set_total_nodes(4);
    applied.set_last_node_index(1);
    applied.set_last_node_id("B");
    command.observe(applied);
    CHECK_FALSE(command.install_tail(applied, nodes, edges));
    CHECK(nodes == std::vector<std::string>{"A", "B", "X", "Y", "C"});

    // Ответ RPC может подтвердить команду раньше, чем старый статус дойдёт по стриму.
    auto confirmed = applied;
    confirmed.set_confirmed_revision(1);
    command.observe(confirmed);
    CHECK_FALSE(command.install_tail(applied, nodes, edges));

    confirmed.set_last_node_index(2);
    confirmed.set_last_node_id("D");
    REQUIRE(command.install_tail(confirmed, nodes, edges));
    CHECK(nodes == std::vector<std::string>{"A", "B", "D", "C"});
    CHECK(edges == std::vector<std::string>{"AB", "BD", "DC"});
}

TEST_CASE("A second detour keeps the travelled prefix and the goal", "[remaining-detour]") {
    auto previous = progress(2, 2, 3);
    previous.set_total_nodes(6);
    previous.set_last_node_index(2);
    previous.set_last_node_id("B");
    previous.set_waiting_for_release(true);

    auto saved = request();
    saved.set_revision(3);
    auto* tail = saved.mutable_replace_tail();
    tail->set_from_index(2);
    tail->add_nodes()->set_node_id("D");
    tail->add_nodes()->set_node_id("C");
    tail->add_edges()->set_edge_id("BD");
    tail->add_edges()->set_edge_id("DC");
    ExtensionCommand command(saved, previous);

    std::vector<std::string> nodes{"A", "P", "B", "X", "Y", "C"};
    std::vector<std::string> edges{"AP", "PB", "BX", "XY", "YC"};
    auto applied = progress(3, 2, 4);
    applied.set_last_node_index(2);
    applied.set_last_node_id("B");
    command.observe(applied);

    // ACK dispatch ещё не означает, что робот принял изменённую геометрию.
    CHECK_FALSE(command.install_tail(applied, nodes, edges));
    CHECK(nodes == std::vector<std::string>{"A", "P", "B", "X", "Y", "C"});
    applied.set_confirmed_revision(3);
    command.observe(applied);
    REQUIRE(command.install_tail(applied, nodes, edges));
    CHECK(nodes == std::vector<std::string>{"A", "P", "B", "D", "C"});
    CHECK(edges == std::vector<std::string>{"AP", "PB", "BD", "DC"});
}
