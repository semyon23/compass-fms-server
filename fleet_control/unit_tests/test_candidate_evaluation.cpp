#include "LinkedFrame.hpp"
#include "assignment/AssignmentRound.hpp"
#include "missions/FinishingMove.hpp"
#include "missions/MoveObservation.hpp"
#include "traffic/TrafficPassages.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using assignment::Availability;
using assignment::CandidateEvaluator;
using assignment::Start;
using replay::json;
using Result = PassageOption::Result;

// Проверяем вход прогноза тем же фильтром, что и MissionRunner::finishing_moves.
// В сохранённом order есть номер ревизии, в State — узел и подтверждение движения.
struct RecordedMove {
    DetourObservation motion;
    bool finishing;
    fms::v1::RobotStatus state;
};

RecordedMove recorded_move(const Graph& graph, const ProtectedRoute& base, const json& row,
                           const TrafficForecast& forecast, Time at) {
    namespace v = fms::v1;
    const auto id = row.at("mission").get<std::string>();
    const auto revision = row.at("revision").get<unsigned>();
    const auto step = row.at("step").get<int>();
    Mission old{.id=id, .map_id=graph.map_id, .robot_id=base.robot, .state="RUNNING", .current_step=step};
    if (row.contains("yield_from")) {
        old.yield_from = row.at("yield_from").get<std::string>();
        old.requested_robot_id = base.robot;
    }
    for (const auto& node : row.at("steps")) old.steps.push_back({node.get<std::string>()});
    v::RobotStatus robot;
    robot.set_robot_id(base.robot);
    robot.set_mission_id(id);
    robot.set_connection(v::CONNECTION_STATE_ONLINE);
    robot.set_operating_mode(v::OPERATING_MODE_AUTOMATIC);
    robot.mutable_safety()->set_emergency_stop(v::EMERGENCY_STOP_NONE);
    robot.mutable_pose()->set_map_id(graph.map_id);
    const auto& pose = row.at("pose");
    robot.mutable_pose()->set_x(pose[0].get<double>());
    robot.mutable_pose()->set_y(pose[1].get<double>());
    robot.mutable_pose()->set_theta(pose[2].get<double>());
    robot.set_localized(true);
    robot.set_driving(row.at("driving").get<bool>());
    robot.set_last_node_id(graph.nodes.at(base.nodes.at(base.reached)).id);
    auto& order = *robot.mutable_observed_order();
    order.set_order_id(id + "-s" + std::to_string(step));
    order.set_update_id(revision);
    order.set_node_sequence(2 * base.reached);
    v::MoveProgress progress;
    progress.set_total_nodes(row.at("nodes").size());
    progress.set_released_nodes(base.nodes.size());
    progress.set_revision(revision);
    progress.set_confirmed_revision(revision);
    progress.set_last_node_index(base.reached);
    progress.set_last_node_id(robot.last_node_id());
    progress.set_waiting_for_release(row.at("waiting").get<bool>());
    const auto age = row.at("age_ms").get<Time>();
    const MoveObservation observed{graph, base, robot, progress, id, static_cast<std::size_t>(step), at - age, age};
    return {observed.motion(forecast, DetourTiming::limits.max_sample_age),
            assignment::finishing_move(old, graph, base, progress, robot, age), std::move(robot)};
}

struct Expected {
    const char* name;
    double metres;
    const char* blocker;
    std::size_t edges;
    std::optional<double> remaining; // Пока цель не выдана, прогноза завершения нет.
};

void compare_starts(const Expected& expected, const json& frame, const Graph& g, routing::Router& router,
                    const replay::LinkedFrame& saved, const std::map<std::string, ProtectedRoute>& held,
                    const std::map<std::string, RecordedMove>& moves, const CandidateEvaluator& candidates) {
    Mission job{.id=frame.at("job").get<std::string>(), .map_id=g.map_id};
    for (const auto& node : frame.at("steps")) job.steps.push_back({node.get<std::string>()});
    const auto goal = g.node_index.at(job.steps.front().node_id);
    const auto idle = frame.at("idle").get<std::string>();
    const auto robot = std::ranges::find(saved.fleet, idle, &TrafficOccupant::robot);
    REQUIRE(robot != saved.fleet.end());
    const Start free{idle, g.node_index.at(robot->node)};
    const auto peer = frame.at("peer").get<std::string>();
    const auto& base = held.at(peer);
    const Start later{peer, goal, assignment::remaining_seconds(base, router)};
    const auto now = candidates.evaluate(job, free, Availability::Idle);
    const auto projected = candidates.evaluate(job, later, Availability::Finishing);
    REQUIRE(now);
    REQUIRE(now->departure);
    CAPTURE(idle, now->empty_metres, now->departure->blocker, now->departure->edges,
            passage_result_name(now->departure->result), peer, later.edge_seconds);
    CHECK(now->approach.nodes.back() == goal);
    CHECK(std::abs(now->empty_metres - expected.metres) < 0.001);
    CHECK(now->departure->blocker == expected.blocker);
    CHECK(now->departure->edges == expected.edges);
    CHECK(now->departure->result == Result::UnknownExit);
    CHECK_FALSE(now->arrival_seconds);
    CHECK_FALSE(candidates.evaluate(job, later, Availability::Idle));
    CHECK_FALSE(candidates.evaluate(job, free, Availability::Finishing));
    if (!expected.remaining) {
        CHECK(g.nodes.at(base.nodes.back()).id == "n044");
        CHECK(now->same_goal.at(peer) == PassageClaim::Horizon);
        CHECK_FALSE(moves.at(peer).finishing);
        CHECK_FALSE(projected);
    } else {
        CHECK(now->same_goal.at(peer) == PassageClaim::Base);
        REQUIRE(moves.at(peer).finishing);
        REQUIRE(projected);
        REQUIRE(projected->arrival_seconds);
        CHECK(*projected->arrival_seconds == later.edge_seconds);
        CHECK(std::abs(*projected->arrival_seconds - *expected.remaining) < 0.001);
        CHECK(projected->empty_metres == 0);
        CHECK_FALSE(projected->departure);
        CHECK_FALSE(projected->same_goal.contains(peer));
    }
    CHECK(job.robot_id.empty());
    CHECK(job.state == "QUEUED");
}

template<class Check>
void on_snapshot(const Graph& g, routing::Router& router, const TimedDetourPlanner& planner,
                 const json& frame, Check check) {
    replay::LinkedFrame saved(g, frame);
    const auto routes = saved.routes();
    std::map<std::string, ProtectedRoute> held;
    TrafficPassages passages;
    for (const auto& [base, plan, next] : routes) {
        held.emplace(base.robot, base);
        for (auto k = base.reached; k < plan.nodes.size(); ++k)
            passages.add(g.map_id, g.nodes.at(plan.nodes[k]).id, plan.robot,
                         k < base.nodes.size() ? TrafficPassages::Part::Retained :
                                                 TrafficPassages::Part::UnreleasedTail);
    }
    const auto before = held;
    std::map<std::string, RecordedMove> moves;
    for (const auto& row : frame.at("routes")) {
        const auto key = row.at("robot").get<std::string>();
        moves.emplace(key, recorded_move(g, held.at(key), row, planner.forecast, frame.at("at_ms").get<Time>()));
    }
    const DetourTiming timing{planner, [&](const auto& base) { return moves.at(base.robot).motion; }, {}};
    const RouteScene scene{g, router, planner.grant_window, saved.fleet, held, {}, [&](const auto& path, auto i, auto skip) {
        return i == path.edges.size() || passages.can_wait(g.map_id, g.nodes.at(path.nodes.at(i)).id,
                                                          path.robot, skip);
    }};
    AssignmentTraffic snapshot(g, saved.fleet, held, &timing);
    for (const auto& [base, plan, next] : routes)
        snapshot.note_intent(base.robot, {plan.nodes, plan.edges}, base.nodes.size());
    const CandidateEvaluator candidates(scene, routes, snapshot);
    check(saved, held, moves, candidates);
    CHECK(held == before);
}

TEST_CASE("Compare a free start and a confirmed finish on the same B17 and A snapshot",
          "[candidate-evaluation][assignment-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto frames = json::parse(std::ifstream(dir / "v10_candidate_evaluation.json"));
    const auto g = replay::read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const TimedDetourPlanner planner(g, map.at("speed").get<double>());
    const Expected checks[] = {
        {"B17-8", 46.285, "amr-06", 0, std::nullopt},
        {"B17-12", 18.567, "amr-05", 2, 3.402},
        {"B17-9", 39.713, "amr-06", 0, 18.250},
        {"A-9", 17.636, "amr-04", 2, 8.412},
        {"A-2", 51.475, "amr-06", 3, 15.164}
    };
    for (const auto& expected : checks) {
        const auto& frame = frames.at(expected.name);
        CAPTURE(expected.name, frame.at("control"));
        on_snapshot(g, router, planner, frame, [&](const auto& saved, const auto& held,
                                                  const auto& moves, const auto& candidates) {
            compare_starts(expected, frame, g, router, saved, held, moves, candidates);
        });
    }
}

using assignment::AssignmentOffer;
using assignment::ArrivalWait;
using Action = assignment::AssignmentChoice::Action;
using Reason = assignment::AssignmentChoice::Reason;

struct RecordedQueue {
    std::vector<Mission> storage;
    std::vector<Mission*> jobs;
    assignment::ReadyTurns turns;

    explicit RecordedQueue(const json& input) {
        for (const auto& row : input.at("queue")) {
            Mission job{.id=row.at("id").get<std::string>(),
                        .created_at_ms=row.at("created_ms").get<std::int64_t>()};
            for (const auto& node : row.at("steps")) job.steps.push_back({node.get<std::string>()});
            if (row.contains("overtaken_line")) turns.overtaken(job);
            storage.push_back(std::move(job));
        }
        for (auto& job : storage) jobs.push_back(&job);
    }
};

// Для каждой миссии сравниваем свободного робота и подтверждённые прибытия.
// Строка 1632 B17 исключает старт на месте у общей точки. Она ещё занята.
std::vector<AssignmentOffer> recorded_offers(
    const Graph& g, routing::Router& router, RecordedQueue& queue, const json& input,
    const replay::LinkedFrame& saved, const std::map<std::string, RecordedMove>& moves,
    const CandidateEvaluator& candidates) {
    std::vector<AssignmentOffer> offers;
    for (auto* job : queue.jobs) {
        job->map_id = g.map_id;
        for (const auto& robot : saved.fleet) {
            if (robot.has_mission || !robot.stationary) continue;
            const auto& denied = input.at("excluded");
            if (std::ranges::any_of(denied, [&](const auto& row) {
                return job->id == row.at("id").template get<std::string>() &&
                       robot.robot == row.at("robot").template get<std::string>();
            })) continue;
            const Start start{robot.robot, g.node_index.at(robot.node)};
            if (auto e = candidates.evaluate(*job, start, Availability::Idle))
                offers.push_back({*job, start, std::move(*e)});
        }
        for (const auto& base : saved.bases) {
            const auto& move = moves.at(base.robot);
            if (!move.finishing) continue;
            const Start start{base.robot, base.nodes.back(), assignment::remaining_seconds(base, router)};
            if (auto e = candidates.evaluate(*job, start, Availability::Finishing))
                offers.push_back({*job, start, std::move(*e), &move.state});
        }
    }
    return offers;
}

struct QueueExample {
    const char* name;
    int wait_ms; // Ноль — ожидание прихода исключено.
    const char* selected;
    Action action;
    Reason reason;
    bool counted;
};

void check_variants(const Graph& g, routing::Router& router, const QueueExample& expected,
                    const json& frame, const RecordedQueue& queue, std::span<const AssignmentOffer> offers) {
    const auto id = frame.at("job").get<std::string>();
    const auto job = std::ranges::find(queue.jobs, id, &Mission::id);
    REQUIRE(job != queue.jobs.end());
    const std::array focus{*job};
    const ArrivalWait::Time now{};
    const auto idle = std::ranges::find_if(offers, [&](const auto& o) {
        return o.job.id == id && o.evaluation.availability == Availability::Idle;
    });
    REQUIRE(idle != offers.end());

    // Сначала проверяем два варианта для одной и той же заявки.
    const auto direct = choose_assignment(g, router, focus, queue.turns, std::span(&*idle, 1), now);
    CHECK(direct.action == Action::StartHead);
    CHECK(direct.selected == 0);
    CHECK_FALSE(direct.wait);
    const auto with_peer = choose_assignment(g, router, focus, queue.turns, offers, now);
    if (expected.wait_ms) {
        REQUIRE(with_peer.action == Action::WaitForArrival);
        REQUIRE(with_peer.wait);
        CHECK_FALSE(with_peer.selected);
        CHECK(with_peer.wait->robot == frame.at("peer").get<std::string>());
        CHECK(with_peer.wait->deadline == now + std::chrono::milliseconds(expected.wait_ms));
        const auto peer = std::ranges::find_if(offers, [&](const auto& o) {
            return o.job.id == id && o.start.robot == with_peer.wait->robot;
        });
        REQUIRE(peer != offers.end());
        const assignment::PendingArrival pending{**job, *with_peer.wait, peer->state};
        const auto repeated = choose_assignment(g, router, focus, queue.turns, offers,
            now + std::chrono::seconds(1), pending);
        REQUIRE(repeated.wait);
        CHECK(repeated.wait->deadline == with_peer.wait->deadline);
        const auto expired = choose_assignment(g, router, focus, queue.turns, offers,
            with_peer.wait->deadline, pending);
        CHECK_FALSE(expired.wait);
        CHECK(expired.action == Action::StartHead);
    } else {
        CHECK(with_peer.action == Action::StartHead);
        CHECK_FALSE(with_peer.wait);
    }
}

void check_queue(const Graph& g, routing::Router& router, const QueueExample& expected, const json& frame,
                 const RecordedQueue& queue, std::span<const AssignmentOffer> offers) {
    // MissionAssigner проходит мимо недопущенной заявки. Её порядок в MissionStore сохраняется.
    auto ready = std::span(queue.jobs);
    while (!ready.empty() && std::ranges::none_of(offers, [&](const auto& o) {
        return &o.job == ready.front() && o.evaluation.availability == Availability::Idle;
    })) ready = ready.subspan(1);
    REQUIRE_FALSE(ready.empty());
    const auto group = choose_assignment(g, router, ready, queue.turns, offers, {});
    REQUIRE(group.action == expected.action);
    CHECK(group.reason == expected.reason);
    REQUIRE(group.selected);
    REQUIRE(*group.selected < offers.size());
    const auto& win = offers[*group.selected];
    CAPTURE(win.job.id, win.start.robot, win.evaluation.empty_metres, group.counted_overtake);
    CHECK(win.job.id.ends_with(expected.selected));
    CHECK(win.start.robot == frame.at("idle").get<std::string>());
    CHECK(win.evaluation.availability == Availability::Idle);
    CHECK(group.counted_overtake == expected.counted);
    CHECK_FALSE(group.wait);
    if (std::string_view(expected.name) == "B17-9") {
        const auto head = std::ranges::find_if(offers, [&](const auto& o) {
            return &o.job == ready.front() && o.evaluation.availability == Availability::Idle;
        });
        REQUIRE(head != offers.end());
        REQUIRE(head->evaluation.departure);
        CHECK(head->evaluation.departure->result == Result::NoStop);
        CHECK(head->evaluation.departure->clear == head->evaluation.approach.edges.size());
        CHECK(win.evaluation.empty_metres == 0);
    }
    for (const auto* m : ready) {
        CHECK(m->robot_id.empty());
        CHECK(m->state == "QUEUED");
    }
}

// Проверяем передачу решения из расчёта в очередь. На вход идут ещё не
// оценённые пары, как в MissionAssigner. Сравнение не должно менять очередь.
void check_round(const Graph& g, routing::Router& router, const QueueExample& expected,
                 const json& frame, const RecordedQueue& queue, const CandidateEvaluator& candidates,
                 const std::map<std::string, RecordedMove>& moves, const replay::LinkedFrame& saved,
                 const json& input) {
    using namespace std::chrono_literals;
    using assignment::SelectedStart;
    std::vector<assignment::AdmittedStart> idle;
    std::vector<assignment::FinishingStart> incoming;
    for (const auto& base : saved.bases) {
        const auto& move = moves.at(base.robot);
        if (move.finishing)
            incoming.push_back({{base.robot, base.nodes.back(), assignment::remaining_seconds(base, router)},
                                &move.state});
    }
    const auto& denied = input.at("excluded");
    for (const auto* job : queue.jobs) {
        for (const auto& robot : saved.fleet) {
            if (robot.has_mission || !robot.stationary) continue;
            if (std::ranges::any_of(denied, [&](const auto& record) {
                return record.at("id") == job->id && record.at("robot") == robot.robot;
            })) continue;
            idle.push_back({*job, {robot.robot, g.node_index.at(robot.node)}});
        }
    }
    auto jobs = std::span(queue.jobs);
    // В B17 у AMR 03 нет допуска к старту №7. Сначала проверяем отказ.
    if (!denied.empty()) {
        const auto refused = assignment::plan_assignment(g, router, candidates, jobs,
            queue.turns, idle, incoming, {});
        REQUIRE(std::holds_alternative<std::monostate>(refused.result));
        jobs = jobs.subspan(1);
    }
    const auto plan = assignment::plan_assignment(g, router, candidates, jobs, queue.turns, idle, incoming, {});
    REQUIRE(plan.reason == expected.reason);
    const auto* pick = std::get_if<SelectedStart>(&plan.result);
    REQUIRE(pick);
    REQUIRE(pick->offset < jobs.size());
    const auto& chosen = *jobs[pick->offset];
    CAPTURE(chosen.id, pick->start.robot, pick->counted_overtake, pick->route.nodes, pick->clear);
    CHECK(chosen.id.ends_with(expected.selected));
    CHECK(pick->mission == chosen.id);
    CHECK(pick->start.robot == frame.at("idle").get<std::string>());
    CHECK(pick->counted_overtake == expected.counted);
    CHECK(pick->clear == (expected.reason != Reason::UnknownTime));
    CHECK(pick->seconds.has_value() == pick->clear);
    const auto evaluated = candidates.evaluate(chosen, pick->start, Availability::Idle);
    REQUIRE(evaluated);
    CHECK(pick->route.nodes == evaluated->approach.nodes);
    CHECK(pick->route.edges == evaluated->approach.edges);
    CHECK(pick->route.seconds == evaluated->approach.seconds);
    CHECK(pick->nominal_seconds <= pick->route.seconds + 0.001);
    CHECK(chosen.state == "QUEUED");
    CHECK(chosen.robot_id.empty());

    const auto focus = std::ranges::find(jobs, frame.at("job").get<std::string>(), &Mission::id);
    REQUIRE(focus != jobs.end());
    const std::array only{*focus};
    const auto single = assignment::plan_assignment(g, router, candidates, only, queue.turns, idle, incoming, {});
    if (!expected.wait_ms) {
        CHECK(std::holds_alternative<SelectedStart>(single.result));
        return;
    }
    const auto* wait = std::get_if<ArrivalWait>(&single.result);
    REQUIRE(wait);
    CHECK(wait->wake_at() == ArrivalWait::Time{} + std::chrono::milliseconds(expected.wait_ms));
    auto state = moves.at(wait->robot).state;
    state.set_driving(false);
    const auto now = wait->deadline - 200ms;
    const auto sync = assignment::plan_assignment(g, router, candidates, only, queue.turns, idle, {}, now,
        assignment::PendingArrival{**focus, *wait, &state});
    const auto* last = std::get_if<ArrivalWait>(&sync.result);
    REQUIRE(last);
    CHECK(last->wake_at() == wait->deadline);
    const auto expired = assignment::plan_assignment(g, router, candidates, only, queue.turns, idle, {},
        wait->deadline, assignment::PendingArrival{**focus, *last, &state});
    REQUIRE(std::holds_alternative<SelectedStart>(expired.result));
    CHECK(std::get<SelectedStart>(expired.result).start.robot == pick->start.robot);
    CHECK((*focus)->robot_id.empty());
}

// Состояние очереди восстанавливаем до назначения. Для B22-freed оставляем
// AMR 01 на месте, как если бы он ещё не получил заявку на строке 3120.
struct ReleaseRound {
    RecordedQueue queue;
    std::vector<assignment::AdmittedStart> idle;
    std::vector<assignment::FinishingStart> incoming;

    ReleaseRound(const Graph& g, routing::Router& router, const json& frame,
                 const replay::LinkedFrame& saved, const std::map<std::string, RecordedMove>& moves)
        : queue(frame) {
        for (auto* job : queue.jobs) {
            job->map_id = g.map_id;
            for (const auto& robot : saved.fleet) {
                if (!robot.has_mission && robot.stationary)
                    idle.push_back({*job, {robot.robot, g.node_index.at(robot.node)}});
            }
        }
        for (const auto& base : saved.bases) {
            const auto& move = moves.at(base.robot);
            if (move.finishing)
                incoming.push_back({{base.robot, base.nodes.back(), assignment::remaining_seconds(base, router)},
                                    &move.state});
        }
    }
};

TEST_CASE("B21 B22 B25 and both orders of the A pair use only known arrivals",
          "[release-assignment][assignment-replay][assignment-round]") {
    using namespace assignment;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto frames = json::parse(std::ifstream(dir / "v10_release_assignment.json"));
    const auto g = replay::read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const TimedDetourPlanner planner(g, map.at("speed").get<double>());
    struct Example {
        const char* name;
        const char* mission;
        Reason reason;
        double metres;
    };
    const Example examples[] = {
        {"B21-9",     "-9",  Reason::QueueOrder,       27.885},
        {"B22-freed", "-9",  Reason::QueueOrder,       27.885},
        {"B25-12",    "-12", Reason::ClearAlternative,  0.000},
        {"B25-7",     "-7",  Reason::ProtectedTurn,    40.831},
        {"B25-9",     "-9",  Reason::QueueOrder,       27.885},
        {"A21-10",    "-10", Reason::ClearAlternative, 38.137},
        {"A21-4",     "-4",  Reason::UnknownTime,      57.851},
        {"A-4",       "-4",  Reason::UnknownTime,      18.586},
        {"A-10",      "-10", Reason::UnknownTime,      30.614},
        {"A23-10",    "-10", Reason::ClearAlternative, 38.137},
        {"A23-4",     "-4",  Reason::UnknownTime,      57.851}
    };
    REQUIRE(frames.size() == std::size(examples) + 2);
    for (const auto& example : examples) {
        const auto& frame = frames.at(example.name);
        CAPTURE(example.name, frame.at("control"));
        on_snapshot(g, router, planner, frame, [&](const auto& saved, const auto&,
                                                   const auto& moves, const auto& candidates) {
            ReleaseRound r(g, router, frame, saved, moves);
            const auto plan = plan_assignment(g, router, candidates, r.queue.jobs, r.queue.turns,
                                              r.idle, r.incoming, {});
            const auto* pick = std::get_if<SelectedStart>(&plan.result);
            REQUIRE(pick);
            CAPTURE(pick->start.robot, pick->mission, assignment_reason(plan.reason));
            CHECK(plan.reason == example.reason);
            CHECK(pick->mission.ends_with(example.mission));
            CHECK(pick->start.robot == frame.at("idle").get<std::string>());
            CHECK(pick->seconds.has_value() == (example.reason != Reason::UnknownTime));
            CHECK(std::abs(cost(g, pick->route).metres - example.metres) < 0.001);
            if (pick->mission.ends_with("-12")) CHECK(pick->counted_overtake);
            if (frame.contains("completed")) {
                CHECK(r.idle.size() == 2);
                CHECK(frame.at("at_ms").get<Time>() - frames.at("B22-9").at("at_ms").get<Time>() == 483);
            }
        });
    }
}

TEST_CASE("B22 waits for one confirmed release without giving a busy robot the next job",
          "[release-assignment][assignment-replay][assignment-round]") {
    using namespace assignment;
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto frames = json::parse(std::ifstream(dir / "v10_release_assignment.json"));
    const auto& frame = frames.at("B22-9");
    const auto g = replay::read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const TimedDetourPlanner planner(g, map.at("speed").get<double>());
    on_snapshot(g, router, planner, frame, [&](const auto& saved, const auto&,
                                               const auto& moves, const auto& candidates) {
        ReleaseRound r(g, router, frame, saved, moves);
        const auto& head = *r.queue.jobs.front();
        const ArrivalWait::Time now{};
        const auto service = std::ranges::find_if(frame.at("routes"), [](const auto& route) {
            return route.at("robot") == "amr-06";
        });
        REQUIRE(service != frame.at("routes").end());
        const auto reserved = std::ranges::find(saved.bases, "amr-06", &ProtectedRoute::robot);
        REQUIRE(reserved != saved.bases.end());
        auto wrong = *service;
        wrong["yield_from"] = "n050";
        CHECK_FALSE(recorded_move(g, *reserved, wrong, planner.forecast, frame.at("at_ms").get<Time>()).finishing);
        for (const auto& peer : r.incoming) {
            if (peer.start.robot != "amr-02") continue;
            REQUIRE(candidates.evaluate(head, peer.start, Availability::Finishing));
            CHECK_FALSE(candidates.evaluate(head, peer.start, Availability::LastEdge));
        }
        const auto run = [&](auto time, std::optional<PendingArrival> previous = {}) {
            return plan_assignment(g, router, candidates, r.queue.jobs, r.queue.turns,
                                   r.idle, r.incoming, time, previous);
        };
        const auto before = plan_assignment(g, router, candidates, r.queue.jobs, r.queue.turns, r.idle, {}, now);
        const auto* immediate = std::get_if<SelectedStart>(&before.result);
        REQUIRE(immediate);
        CHECK(immediate->start.robot == "amr-01");
        CHECK(std::abs(cost(g, immediate->route).metres - 48.004) < 0.001);
        const auto result = run(now);
        REQUIRE(result.reason == Reason::FinishNearby);
        const auto& wait = std::get<ArrivalWait>(result.result);
        REQUIRE(wait.after_release);
        CHECK(wait.robot == "amr-06");
        CHECK(std::abs(wait.after_release->metres - 27.885) < 0.001);
        CHECK(wait.deadline == now + 6621ms);
        auto state = moves.at(wait.robot).state;
        const PendingArrival pending{head, wait, &state};
        const auto repeated = run(now + 200ms, pending);
        REQUIRE(std::holds_alternative<ArrivalWait>(repeated.result));
        CHECK(std::get<ArrivalWait>(repeated.result).deadline == wait.deadline);
        // Между назначением и финишем уступки AMR 05 принял ещё два ребра.
        // Проверяем новый снимок с тем же сроком ожидания AMR 06.
        const auto& middle = frames.at("B22-review");
        const auto elapsed = std::chrono::milliseconds(middle.at("at_ms").get<Time>() - frame.at("at_ms").get<Time>());
        REQUIRE(elapsed == 349ms);
        on_snapshot(g, router, planner, middle, [&](const auto& next, const auto& held,
                                                    const auto& robots, const auto& fresh) {
            ReleaseRound review(g, router, middle, next, robots);
            CHECK(held.at("amr-05").nodes.size() == 8);
            const auto& job = *review.queue.jobs.front();
            REQUIRE(job.id == head.id);
            const auto without_wait = plan_assignment(g, router, fresh, review.queue.jobs, review.queue.turns,
                review.idle, review.incoming, now + elapsed);
            CHECK(without_wait.reason == Reason::UnknownTime);
            const auto plan = plan_assignment(g, router, fresh, review.queue.jobs, review.queue.turns,
                review.idle, review.incoming, now + elapsed, PendingArrival{job, wait, &robots.at(wait.robot).state});
            REQUIRE(plan.reason == Reason::FinishNearby);
            const auto& kept = std::get<ArrivalWait>(plan.result);
            CHECK(kept.robot == wait.robot);
            CHECK(kept.deadline == wait.deadline);
            const auto stopped = plan_assignment(g, router, fresh, review.queue.jobs, review.queue.turns,
                review.idle, {}, now + elapsed, PendingArrival{job, wait, &robots.at(wait.robot).state});
            CHECK(stopped.reason == Reason::UnknownTime);
            const auto expired = plan_assignment(g, router, fresh, review.queue.jobs, review.queue.turns,
                review.idle, review.incoming, wait.deadline, PendingArrival{job, wait, &robots.at(wait.robot).state});
            CHECK(expired.reason == Reason::UnknownTime);
        });
        const auto check_start = [](const AssignmentPlan& plan) {
            const auto* pick = std::get_if<SelectedStart>(&plan.result);
            REQUIRE(pick);
            CHECK(pick->start.robot == "amr-01");
        };
        check_start(run(wait.deadline, pending));
        state.set_paused(true);
        check_start(run(now + 250ms, pending));
        state.set_paused(false);
        state.mutable_observed_order()->set_update_id(wait.revision + 1);
        check_start(run(now + 250ms, pending));
        state.mutable_observed_order()->set_update_id(wait.revision);
        check_start(run(now + 250ms, PendingArrival{head, wait, nullptr}));
        Mission other{.id="also-queued", .map_id=g.map_id, .priority=0};
        r.queue.jobs.push_back(&other);
        check_start(run(now));
        r.queue.jobs.pop_back();
        std::erase_if(r.incoming, [&](const auto& peer) { return peer.start.robot == wait.robot; });
        check_start(run(now)); // У второго кандидата впереди три ребра.
        check_start(run(now + 250ms, pending)); // Закрыт путь или потеряно подтверждение.
        state.set_driving(false);
        const auto stop = run(now + 375ms, pending);
        REQUIRE(std::holds_alternative<ArrivalWait>(stop.result));
        const auto& closing = std::get<ArrivalWait>(stop.result);
        CHECK(closing.wake_at() == now + 875ms);
        state.set_last_node_id("n050");
        state.mutable_observed_order()->set_idle(true);
        state.mutable_observed_order()->set_node_sequence(6);
        const PendingArrival sync{head, closing, &state};
        const auto again = run(now + 479ms, sync);
        REQUIRE(std::holds_alternative<ArrivalWait>(again.result));
        CHECK(std::get<ArrivalWait>(again.result).wake_at() == closing.wake_at());
        check_start(run(closing.wake_at(), sync));
        // IDLE и закрытие уступки разделены четырьмя миллисекундами.
        // Только второй снимок допускает AMR 06 к обычному сравнению.
        const auto& freed = frames.at("B22-freed");
        on_snapshot(g, router, planner, freed, [&](const auto& next, const auto&,
                                                   const auto& robots, const auto& fresh) {
            ReleaseRound after(g, router, freed, next, robots);
            REQUIRE(after.idle.size() == 2);
            const auto& job = *after.queue.jobs.front();
            REQUIRE(job.id == head.id);
            const auto plan = plan_assignment(g, router, fresh, after.queue.jobs, after.queue.turns,
                after.idle, after.incoming, now + 483ms, PendingArrival{job, closing, &state});
            const auto* pick = std::get_if<SelectedStart>(&plan.result);
            REQUIRE(pick);
            CHECK(pick->start.robot == wait.robot);
            CHECK(pick->start.node == g.node_index.at("n050"));
            CHECK(pick->start.edge_seconds == 0.);
            CHECK(std::abs(cost(g, pick->route).metres - wait.after_release->metres) < 0.001);
        });
        CHECK(head.state == "QUEUED");
        CHECK(head.robot_id.empty());
    });
}

TEST_CASE("Compare dispatch, waiting and independent work on B17 and A",
          "[assignment-choice][assignment-replay][assignment-round]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto frames = json::parse(std::ifstream(dir / "v10_candidate_evaluation.json"));
    const auto queues = json::parse(std::ifstream(dir / "v10_assignment_queue.json"));
    const auto g = replay::read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const TimedDetourPlanner planner(g, map.at("speed").get<double>());
    const QueueExample examples[] = {
        {"B17-8",      0, "-8",  Action::StartHead,  Reason::UnknownTime, false},
        {"B17-12",  6403, "-10", Action::StartOther, Reason::ClearAlternative, false},
        {"B17-9",      0, "-12", Action::StartOther, Reason::ClearAlternative, true},
        {"A-9",    11412, "-1",  Action::StartOther, Reason::ClearAlternative, true},
        {"A-2",        0, "-8",  Action::StartHead,  Reason::ProtectedTurn, false}
    };
    REQUIRE(queues.size() == std::size(examples));
    for (const auto& example : examples) {
        const auto& frame = frames.at(example.name);
        const auto& input = queues.at(example.name);
        CAPTURE(example.name, frame.at("control"));
        RecordedQueue queue(input);
        on_snapshot(g, router, planner, frame, [&](const auto& saved, const auto&,
                                                  const auto& moves, const auto& candidates) {
            const auto offers = recorded_offers(g, router, queue, input, saved, moves, candidates);
            check_variants(g, router, example, frame, queue, offers);
            check_queue(g, router, example, frame, queue, offers);
            check_round(g, router, example, frame, queue, candidates, moves, saved, input);
        });
    }
}

struct Crossing {
    Graph graph{.map_id="floor", .version=1};
    std::vector<TrafficOccupant> fleet{{"R","floor","A",true,false}, {"P","floor","Y",true,true}};
    std::map<std::string, ProtectedRoute> held{{"P", {"P","other","floor",1,{3}}}};
    ProtectedRoute other{"P","other","floor",1,{3,1,4},{2,3}};
    Mission job{.id="job", .map_id="floor", .steps={{"G"}}};
    Start idle{"R", 0};

    Crossing() {
        for (const char c : std::string_view("AXGYZ")) {
            const std::string id(1, c);
            graph.node_index[id] = graph.nodes.size();
            graph.nodes.push_back({id, 3. * graph.nodes.size(), 0.});
        }
        graph.edges = {{"AX",0,1,1.}, {"XG",1,2,2.}, {"YX",3,1,2.}, {"XZ",1,4,2.}};
        for (unsigned i = 0; i < graph.edges.size(); ++i) graph.edge_index[graph.edges[i].id] = i;
    }
};

TEST_CASE("Assignment checks the next exit before offering a start", "[assignment-round]") {
    Crossing x;
    routing::Router router(x.graph, 1.);
    const TimedDetourPlanner planner(x.graph, 1.);
    const RouteScene scene{x.graph, router, planner.grant_window, x.fleet, x.held, {},
                           [](const auto&, auto, auto) { return true; }};
    const std::array routes{PassageRoute{x.held.at("P"), x.other}};
    const DetourTiming timing{planner, [](const auto&) { return DetourObservation{.boundary_state_ms=123}; }, {}};
    const AssignmentTraffic snapshot(x.graph, x.fleet, x.held, &timing);
    const CandidateEvaluator candidates(scene, routes, snapshot);
    const std::array queue{&x.job};
    const std::array idle{assignment::AdmittedStart{x.job, x.idle}};
    const auto plan = assignment::plan_assignment(x.graph, router, candidates, queue, {}, idle, {}, {});
    CHECK(std::holds_alternative<std::monostate>(plan.result));
    CHECK(assignment::assignment_reason(plan.reason) == "blocked_departure");
    CHECK(x.job.state == "QUEUED");
    CHECK(x.held.at("P").edges.empty());
}

TEST_CASE("An arriving robot can start only in the next idle snapshot", "[assignment-round]") {
    Crossing x;
    x.held.clear();
    x.fleet = {{"P", "floor", "G", false, true}};
    routing::Router router(x.graph, 1.);
    const GrantWindow window(x.graph, 1.);
    const std::array jobs{&x.job};
    const std::array idle{assignment::AdmittedStart{x.job, {"P", 2}}};
    const auto review = [&] {
        const RouteScene scene{x.graph, router, window, x.fleet, x.held, {},
                               [](const auto&, auto, auto) { return true; }};
        const AssignmentTraffic snapshot(x.graph, x.fleet, x.held);
        const CandidateEvaluator candidates(scene, {}, snapshot);
        return assignment::plan_assignment(x.graph, router, candidates, jobs, {}, idle, {}, {});
    };
    CHECK(review().reason == Reason::NoIdleCandidate);
    x.fleet[0].stationary = true;
    CHECK(review().reason == Reason::NoIdleCandidate);
    x.fleet[0].has_mission = false;
    const auto start = review();
    REQUIRE(std::holds_alternative<assignment::SelectedStart>(start.result));
    const auto& pick = std::get<assignment::SelectedStart>(start.result);
    CHECK(pick.start.robot == "P");
    CHECK(pick.route.nodes == std::vector<std::uint32_t>{2});
    CHECK(pick.seconds == 0.);
    CHECK(pick.clear);
    CHECK_FALSE(pick.counted_overtake);
    CHECK(x.job.state == "QUEUED");
}

TEST_CASE("The candidate exposes a lost exit and respects an earlier grant", "[candidate-evaluation]") {
    Crossing x;
    routing::Router router(x.graph, 1.);
    const TimedDetourPlanner planner(x.graph, 1.);
    const RouteScene scene{x.graph, router, planner.grant_window, x.fleet, x.held, {},
                           [](const auto&, auto, auto) { return true; }};
    const std::array routes{PassageRoute{x.held.at("P"), x.other}};
    const auto before = x.held;
    const auto planned = CandidateEvaluator(scene, routes, AssignmentTraffic(x.graph, x.fleet, x.held)).evaluate(x.job, x.idle, Availability::Idle);
    REQUIRE(planned);
    REQUIRE(planned->departure);
    CHECK(planned->arrival_seconds == 3.);
    CHECK(planned->empty_metres == 3.);
    CHECK(planned->departure->neighbors.at("P") == PassageClaim::Horizon);
    CHECK(planned->departure->delayed.empty());

    unsigned samples = 0;
    const DetourTiming timing{planner, [&](const auto&) {
        ++samples;
        return DetourObservation{.boundary_state_ms=123};
    }, {}};
    const AssignmentTraffic snapshot(x.graph, x.fleet, x.held, &timing);
    const CandidateEvaluator candidates(scene, routes, snapshot);
    const auto ready = candidates.evaluate(x.job, x.idle, Availability::Idle);
    REQUIRE(ready);
    REQUIRE(ready->departure);
    CHECK(ready->departure->delayed == std::set<std::string>{"P"});
    REQUIRE(candidates.evaluate(x.job, x.idle, Availability::Idle));
    CHECK(samples == 1);
    const auto prior = CandidateEvaluator(scene, routes, snapshot, std::span(&x.other, 1))
        .evaluate(x.job, x.idle, Availability::Idle);
    REQUIRE(prior);
    REQUIRE(prior->departure);
    CHECK(prior->departure->result == Result::PriorGrant);
    CHECK_FALSE(prior->arrival_seconds);
    CHECK(x.held == before);
}

TEST_CASE("An on-site candidate needs no departure and cannot inherit an old plan", "[candidate-evaluation]") {
    Crossing x;
    x.held.clear();
    x.fleet.resize(1);
    routing::Router router(x.graph, 1.);
    const GrantWindow window(x.graph, 1.);
    const RouteScene scene{x.graph, router, window, x.fleet, x.held, {}, [](const auto&, auto, auto) { return true; }};
    const AssignmentTraffic snapshot(x.graph, x.fleet, x.held);
    const CandidateEvaluator candidates(scene, {}, snapshot);
    x.job.steps.front().node_id = "A";
    const auto local = candidates.evaluate(x.job, x.idle, Availability::Idle);
    REQUIRE(local);
    CHECK(local->arrival_seconds == 0.);
    CHECK(local->empty_metres == 0.);
    CHECK_FALSE(local->departure);
    CHECK_FALSE(candidates.evaluate(x.job, {"R", 1}, Availability::Idle));
    CHECK_FALSE(candidates.evaluate(x.job, {"missing", 0}, Availability::Idle));
    CHECK_FALSE(candidates.evaluate(x.job, {"R", 0, 0.1}, Availability::Idle));
    x.job.steps.front().node_id = "G";
    const auto open = candidates.evaluate(x.job, x.idle, Availability::Idle);
    REQUIRE(open);
    REQUIRE(open->departure);
    CHECK(open->departure->result == Result::Drive);
    CHECK(open->departure->edges == 2);
    CHECK(open->arrival_seconds == 3.);
    x.job.steps.front().node_id = "Y";
    CHECK_FALSE(candidates.evaluate(x.job, x.idle, Availability::Idle));
    x.job.steps.front().node_id = "A";
    x.job.map_id = "other";
    CHECK_FALSE(candidates.evaluate(x.job, x.idle, Availability::Idle));
    x.job.map_id = "floor";
    x.job.requested_robot_id = "R";
    CHECK_FALSE(candidates.evaluate(x.job, x.idle, Availability::Idle));
    x.job.requested_robot_id.clear();
    x.job.steps.front().actions.push_back({{"actionType","load"}});
    CHECK_FALSE(candidates.evaluate(x.job, x.idle, Availability::Idle));
}

TEST_CASE("A finishing robot keeps its remaining trip separate from the empty approach", "[candidate-evaluation]") {
    Crossing x;
    x.fleet = {{"P", "floor", "Y", false, true}};
    auto& base = x.held.at("P");
    base.nodes.push_back(1);
    base.edges.push_back(2);
    base.terminal_parking = true;
    routing::Router router(x.graph, 1.);
    const GrantWindow window(x.graph, 1.);
    const RouteScene scene{x.graph, router, window, x.fleet, x.held, {}, [](const auto&, auto, auto) { return true; }};
    const std::array routes{PassageRoute{base, base}};
    const Start finishing{"P", 1, 2.};
    CHECK_FALSE(CandidateEvaluator(scene, routes, AssignmentTraffic(x.graph, x.fleet, x.held)).evaluate(x.job, finishing, Availability::Finishing));
    const TimedDetourPlanner planner(x.graph, 1.);
    DetourObservation state{.moving_order=DetourOrder{1, 3}, .confirmed_exit_edges=1};
    const DetourTiming timing{planner, [&](const auto&) { return state; }, {}};
    const auto evaluate = [&](std::span<const PassageRoute> view, const Start& peer) {
        const AssignmentTraffic snapshot(x.graph, x.fleet, x.held, &timing);
        return CandidateEvaluator(scene, view, snapshot).evaluate(x.job, peer, Availability::Finishing);
    };
    const auto next = evaluate(routes, finishing);
    REQUIRE(next);
    CHECK(next->arrival_seconds == 4.);
    CHECK(next->empty_metres == 2.);
    CHECK_FALSE(next->departure);
    CHECK_FALSE(evaluate(routes, {"P", 1, 1.}));
    CHECK_FALSE(evaluate({}, finishing));
    const std::array changed{PassageRoute{base, x.other}};
    // Нельзя оставить часть пути в horizon и одновременно отметить конечную парковку.
    CHECK_FALSE(evaluate(changed, finishing));
    x.other.key = "stale";
    CHECK_FALSE(evaluate(changed, finishing));
    state.confirmed_exit_edges = 0;
    CHECK_FALSE(evaluate(routes, finishing));
    state.confirmed_exit_edges = 1;
    state.moving_order = DetourOrder{2, 3};
    CHECK_FALSE(evaluate(routes, finishing));
    state.moving_order.reset();
    CHECK_FALSE(evaluate(routes, finishing));
    state.moving_order = DetourOrder{1, 3};
    base.terminal_parking = false;
    CHECK_FALSE(evaluate(routes, finishing));
}
} // namespace
