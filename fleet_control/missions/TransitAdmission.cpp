#include "missions/MissionRunner.hpp"

#include "fleet/Availability.hpp"
#include "traffic/TransitYield.hpp"

#include <algorithm>
#include <boost/asio/co_spawn.hpp>
#include <cmath>
#include <exception>
#include <format>
#include <utility>
#include <spdlog/spdlog.h>

namespace {

bool stopped_at_transit_origin(const Graph& graph, const traffic::ProtectedRoute& base,
    const fms::v1::RobotStatus* robot, const std::string& mission, const fms::v1::MoveProgress& progress) {
    if (!robot || base.reached != 0 || progress.last_node_index() != 0 || progress.waiting_for_release() ||
        !progress.update_rejected().empty() ||
        progress.released_nodes() != base.nodes.size() || robot->observed_order().node_sequence() != 0) return false;

    // Поток миссий может подтвердить base раньше, чем дойдёт тот же State робота.
    const auto revision = progress.confirmed_revision();
    const auto observed = robot->observed_order().update_id();
    return observed <= revision && revision - observed <= 1 &&
        recovery_assessment::matches_order(*robot, mission, 0, observed) &&
        stopped_on_node(*robot, graph, graph.nodes[base.nodes.front()].id);
}

bool awaiting_parking_arrival(const Graph& graph, const traffic::ProtectedRoute& base,
    const fms::v1::RobotStatus* robot, const std::string& mission, std::uint32_t revision) {
    if (!robot || robot->driving() || robot->paused() || !robot->localized() || !robot->has_pose() ||
        robot->pose().map_id() != graph.map_id || robot->safety().field_violation() ||
        robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
        base.map != graph.map_id || base.version != graph.version || !base.terminal_parking ||
        base.reached + 2 != base.nodes.size()) return false;

    const auto& from = graph.nodes[base.nodes[base.reached]];
    const auto& parking = graph.nodes[base.nodes.back()];
    const auto& order = robot->observed_order();
    const auto final_sequence = 2 * (base.nodes.size() - 1);
    if (order.idle()) {
        return robot->mission_id().empty() && order.order_id() == mission + "-s0" &&
            order.update_id() == revision && order.node_sequence() == final_sequence &&
            stopped_on_node(*robot, graph, parking.id);
    }

    if (!recovery_assessment::matches_order(*robot, mission, 0, revision) ||
        !((order.node_sequence() == 2 * base.reached && robot->last_node_id() == from.id) ||
          (order.node_sequence() == final_sequence && robot->last_node_id() == parking.id))) return false;

    // State может сначала сообщить об остановке у стоянки, а потом обновить lastNodeId.
    const auto& pose = robot->pose();
    const auto to_parking = std::hypot(pose.x() - parking.x, pose.y() - parking.y);
    return to_parking <= kOnNodeTolerance && to_parking < std::hypot(pose.x() - from.x, pose.y() - from.y);
}

} // namespace

bool MissionRunner::transit_yield_current(const Mission& move) {
    if (!move.transit_yield) return true;
    const auto& yield = *move.transit_yield;
    const auto* waiting = missions_.find(yield.waiting_mission);
    const auto now = now_ms();
    if (now >= yield.until_ms || !waiting || waiting->state != "RUNNING" ||
        waiting->map_id != move.map_id || !waiting->current_step || extensions_.contains(waiting->id)) return false;
    const auto base = traffic_routes_.find(waiting->robot_id);
    const auto plan = plans_.find(waiting->id);
    const auto step = static_cast<std::size_t>(*waiting->current_step);
    const auto* graph = maps_.find(move.map_id);
    if (!graph || base == traffic_routes_.end() || plan == plans_.end() || step >= plan->second.progress.size() ||
        !yielding::Boundary{*waiting, base->second, plan->second.progress[step].revision(), now}.matches(yield) ||
        !at_tail_boundary(*waiting, plan->second, step, *graph) || move.steps.size() != 1) return false;

    // Состояние очереди проверяем снова после записи в БД. Собственная
    // служебная заявка уже содержит эту точку в качестве цели.
    const auto destination = graph->find_node(move.steps.front().node_id);
    if (!destination) return false;
    auto active = missions_.active();
    std::erase_if(active, [&](const Mission* mission) { return mission->id == move.id; });
    if (std::ranges::any_of(active, [&](const Mission* mission) {
            return mission->robot_id == move.requested_robot_id ||
                   mission->requested_robot_id == move.requested_robot_id;
        })) return false;
    const auto goals = work_point::remaining_arrival_nodes(*graph, active, {});
    return std::ranges::find(goals, *destination) == goals.end();
}

std::optional<routing::Route> MissionRunner::transit_yield_route(const Mission& move, const Graph& graph,
    const std::string& robot, std::uint32_t from) {
    if (!transit_yield_current(move) || graph.nodes[from].id != move.yield_from) return {};
    const auto* status = traffic_availability_->live_status(robot, mission_stream_instance_);
    auto* router = maps_.router(graph.map_id);
    const auto* timed = maps_.timed_detour(graph.map_id);
    const auto destination = graph.find_node(move.steps.front().node_id);
    if (!status || (move.state == "QUEUED" && !status->observed_order().idle()) ||
        !stopped_on_node(*status, graph, move.yield_from) ||
        !router || !timed || !destination) return {};
    auto active = missions_.active();
    std::erase_if(active, [&](const Mission* mission) { return mission->id == move.id; });
    const auto protection = departure_protection(graph, active, robot, true);
    const auto occupants = traffic_availability_->traffic_occupants();
    std::vector<traffic::ProtectedRoute> held;
    for (const auto& [id, base] : traffic_routes_) {
        if (id != robot && base.map == graph.map_id) held.push_back(base);
    }
    auto route = traffic::transit_parking_path(graph, *router, timed->grant_window,
        {occupants, held, protection.goals, protection.exits, protection.passages}, robot, from, *destination);
    const auto left = static_cast<double>(move.transit_yield->until_ms - now_ms()) / 1000;
    if (route && route->seconds + traffic::TransitYield::state_margin_seconds >= left) return {};
    return route;
}

const traffic::ProtectedRoute* MissionRunner::confirmed_transit_base(const Mission& move) const {
    const auto plan = plans_.find(move.id);
    if (plan == plans_.end() || plan->second.progress.empty()) return nullptr;
    const auto& progress = plan->second.progress.front();
    if (progress.released_nodes() <= 1 || progress.confirmed_revision() != progress.revision()) return nullptr;

    const auto base = traffic_routes_.find(move.robot_id);
    if (base == traffic_routes_.end() || base->second.key != move.id + "/" +
        std::to_string(journal_attempt(move.id)) + "/s0") return nullptr;
    return &base->second;
}

std::optional<traffic::TransitClearance> MissionRunner::transit_clearance(
    const GrantCandidate& candidate, const Graph& graph, const traffic::ProtectedRoute& current,
    std::span<const Mission* const> moves, std::int64_t now, std::chrono::steady_clock::time_point tick) {
    const auto revision = candidate.plan->progress[candidate.step].revision();
    const yielding::Boundary at{*candidate.mission, current, revision, now};
    for (const auto* move : moves) {
        const auto& yield = *move->transit_yield;
        if (move->map_id != current.map || !at.matches(yield)) continue;
        // Истёкший срок тоже передаём. Для этого выезда действует один предел.
        if (const auto* base = confirmed_transit_base(*move)) {
            const auto* robot = traffic_availability_->live_status(base->robot, mission_stream_instance_);
            auto& plan = plans_.at(move->id);
            const auto& progress = plan.progress.front();
            const auto confirmed = progress.confirmed_revision();
            const bool running = move->state == "RUNNING";
            auto start_until = plan.transit_start.deadline(confirmed, tick);
            if (start_until && (!running || !stopped_at_transit_origin(graph, *base, robot, move->id, progress))) {
                // Движение, пауза или потеря подходящего State закрывают окно этой ревизии.
                plan.transit_start.finish();
                start_until.reset();
            }
            return traffic::TransitClearance{base->key, tick + std::chrono::milliseconds(yield.until_ms - now),
                running && awaiting_parking_arrival(graph, *base, robot, move->id, confirmed), start_until};
        }
    }
    return {};
}

std::vector<std::string> MissionRunner::yield_candidates(
    const Graph& graph, std::span<Mission* const> active, const yielding::YieldPlanner& planner) const {
    const auto busy = missions_.busy_robots();
    std::vector<std::string> idle;
    for (const auto& robot : traffic_availability_->idle_robots()) {
        const auto* status = traffic_availability_->live_status(robot.robot_id, mission_stream_instance_);
        if (robot.map_id != graph.map_id || busy.contains(robot.robot_id) ||
            planner.requested(robot.robot_id) ||
            !status || !stopped_on_node(*status, graph, robot.last_node_id)) continue;
        if (std::ranges::any_of(active, [&](const Mission* mission) {
                return mission->requested_robot_id == robot.robot_id && !mission->finished();
            })) continue;
        idle.push_back(robot.robot_id);
    }
    return idle;
}

bool MissionRunner::try_transit_yield(const GrantCandidate& candidate, const Graph& graph,
    std::span<Mission* const> active, std::span<const traffic::TrafficOccupant> occupants,
    std::span<const traffic::ProtectedRoute> held, const traffic::ProtectedRoute& wanted,
    const traffic::GateResult& allowed, std::int64_t now, bool& searched) {
    const auto& job = *candidate.mission;
    const auto& current = traffic_routes_.at(job.robot_id);
    const yielding::Boundary at{job, current, candidate.plan->progress[candidate.step].revision(), now};
    const yielding::Observations read{
        [&](const auto& robot) { return missions_.last_visit(robot); },
        [&](const Mission& move) { return confirmed_transit_base(move) != nullptr; },
        [&](const auto& id) { return missions_.creating(id); }};
    auto& planner = candidate.plan->yields;
    using Next = yielding::YieldPlanner::Next;
    switch (planner.review(at, occupants, active, read, creating_transit_yield_, searched)) {
        case Next::CheckRoute: return false;
        case Next::AwaitBase: return true;
        case Next::FindExit: break;
    }

    auto* router = maps_.router(graph.map_id);
    const auto* timed = maps_.timed_detour(graph.map_id);
    if (!router || !timed) return false;
    const auto direct = router->path_seconds(std::span(wanted.edges).subspan(current.nodes.size() - 1));
    const auto budget = planner.budget_seconds(allowed, direct, now);
    if (!(budget > traffic::TransitYield::state_margin_seconds)) return false;

    const auto idle = yield_candidates(graph, active, planner);
    if (idle.empty()) return false;
    // Не тратим единственный поиск за такт на робота, который занят другой миссией.
    if (allowed.granted && !allowed.detour && !std::ranges::contains(idle, allowed.blocking_robot)) return false;
    searched = true;
    const auto protection = departure_protection(graph, active, {}, true);
    const auto proposal = traffic::plan_transit_yield(graph, *router, timed->grant_window,
        {occupants, held, protection.goals, protection.exits, protection.passages}, wanted, idle, budget);
    if (!proposal) return false;
    auto request = planner.propose(at, graph, *proposal);
    if (!request) return false;
    start_transit_yield(planner, std::move(*request), now, *proposal, direct);
    return true;
}

void MissionRunner::start_transit_yield(yielding::YieldPlanner& planner, yielding::Request request,
    std::int64_t now, const traffic::TransitYield& proposal, double direct) {
    auto move = yielding::make_mission(std::move(request), now);
    planner.started(move);
    const auto& waiting = move.transit_yield->waiting_mission;
    detour_waits_.erase(waiting);
    creating_transit_yield_ = true;
    spdlog::info("[traffic] {} waits for transit yield {} from {} to {} ({} moves, {:.2f}s to clear, {:.2f}s direct)",
                 waiting, move.requested_robot_id, move.yield_from, move.steps.front().node_id,
                 proposal.moves.size(), proposal.seconds, direct);
    // Сохраняем один переезд. Следующий рассчитываем по новому State;
    // даже потеря ответа БД не задерживает цикл выдачи остальным роботам.
    asio::co_spawn(io_context_, save_transit_yield(std::move(move)), [](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[traffic] transit yield creation failed: {}", e.what());
        }
    });
}

asio::awaitable<void> MissionRunner::save_transit_yield(Mission move) {
    try {
        co_await missions_.create(std::move(move));
    } catch (...) {
        creating_transit_yield_ = false;
        throw;
    }
    creating_transit_yield_ = false;
}

asio::awaitable<void> MissionRunner::cancel_stale_transit_yield(std::string id) {
    const auto* move = missions_.find(id);
    if (!move || move->state != "RUNNING" || extensions_.contains(id) || transit_yield_current(*move)) co_return;
    const auto base = traffic_routes_.find(move->robot_id);
    if (base != traffic_routes_.end() && base->second.nodes.size() == 1) {
        co_await journaled_cancel(std::move(id), "transit yield expired or parking requested");
    }
}
