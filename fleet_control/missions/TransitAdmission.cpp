#include "missions/MissionRunner.hpp"

#include "fleet/Availability.hpp"
#include "traffic/TransitYield.hpp"

#include <algorithm>
#include <boost/asio/co_spawn.hpp>
#include <cmath>
#include <exception>
#include <format>
#include <random>
#include <spdlog/spdlog.h>

namespace {

bool same_boundary(const TransitYieldContext& yield, const traffic::ProtectedRoute& base, std::uint32_t revision) {
    return yield.base == base.key && yield.revision == revision;
}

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
    if (now_ms() >= yield.until_ms || !waiting || waiting->state != "RUNNING" ||
        waiting->map_id != move.map_id || !waiting->current_step || extensions_.contains(waiting->id)) return false;
    const auto base = traffic_routes_.find(waiting->robot_id);
    const auto plan = plans_.find(waiting->id);
    const auto step = static_cast<std::size_t>(*waiting->current_step);
    const auto* graph = maps_.find(move.map_id);
    if (!graph || base == traffic_routes_.end() || plan == plans_.end() || step >= plan->second.progress.size() ||
        !same_boundary(yield, base->second, plan->second.progress[step].revision()) ||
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
    for (const auto* move : moves) {
        const auto& yield = *move->transit_yield;
        if (yield.waiting_mission != candidate.mission->id || move->map_id != current.map ||
            !same_boundary(yield, current, revision)) continue;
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

bool MissionRunner::try_transit_yield(const GrantCandidate& candidate, const Graph& graph,
    std::span<Mission* const> active, std::span<const traffic::TrafficOccupant> occupants,
    std::span<const traffic::ProtectedRoute> held, const traffic::ProtectedRoute& wanted,
    const traffic::GateResult& allowed, std::int64_t now, bool& searched) {
    const auto& waiting = *candidate.mission;
    const auto& current = traffic_routes_.at(waiting.robot_id);
    if (!waiting.yield_from.empty()) return false;

    const auto revision = candidate.plan->progress[candidate.step].revision();
    auto& wait = candidate.plan->transit_wait;
    if (wait && (wait->base != current.key || wait->revision != revision)) wait.reset();
    const auto remember = [&](const TransitYieldContext& yield, const std::string& robot) {
        if (!wait) wait = Plan::TransitWait{current.key, revision, yield.until_ms, {}, {}};
        wait->until_ms = std::min(wait->until_ms, yield.until_ms);
        if (std::ranges::find(wait->requested, robot) == wait->requested.end()) wait->requested.push_back(robot);
    };
    if (!wait) {
        // Перезапуск между переездами восстанавливает срок из последних
        // подтверждённых финишей, которые MissionStore уже загрузил из БД.
        for (const auto& peer : occupants) {
            const auto* visit = missions_.last_visit(peer.robot);
            if (!visit || visit->map != graph.map_id || !visit->transit_yield) continue;
            const auto& yield = *visit->transit_yield;
            if (yield.waiting_mission == waiting.id && same_boundary(yield, current, revision))
                remember(yield, peer.robot);
        }
    }

    bool other_move = false;
    for (const auto* move : active) {
        const auto& yield = move->transit_yield;
        if (!yield || move->map_id != graph.map_id) continue;
        const auto live = yield->until_ms > now && move->state != "CANCELING";
        if (yield->waiting_mission == waiting.id && same_boundary(*yield, current, revision)) {
            remember(*yield, move->requested_robot_id);
            if (live) {
                wait->move = move->id;
                // После подтверждения base решение принимает FixedRouteGate.
                // Если выезд встал или объезд выгоднее, повторно его не задерживаем.
                return !confirmed_transit_base(*move);
            }
        } else if (live) {
            other_move = true;
        }
    }
    if (wait && wait->until_ms <= now) return false;
    if (wait && creating_transit_yield_ && missions_.creating(wait->move)) return true;
    if (searched || creating_transit_yield_ || other_move || (wait && wait->requested.size() >= 2)) return false;

    auto* router = maps_.router(graph.map_id);
    const auto* timed = maps_.timed_detour(graph.map_id);
    if (!router || !timed) return false;
    const auto tail = std::span(wanted.edges).subspan(current.nodes.size() - 1);
    const auto direct = router->path_seconds(tail);
    auto budget = traffic::TransitYield::max_wait_seconds;
    if (allowed.detour) budget = std::min(budget, allowed.detour->seconds - direct);
    if (wait) budget = std::min(budget, static_cast<double>(wait->until_ms - now) / 1000);
    if (!(budget > traffic::TransitYield::state_margin_seconds)) return false;

    const auto busy = missions_.busy_robots();
    std::vector<std::string> idle;
    for (const auto& robot : traffic_availability_->idle_robots()) {
        const auto* status = traffic_availability_->live_status(robot.robot_id, mission_stream_instance_);
        if (robot.map_id != graph.map_id || busy.contains(robot.robot_id) ||
            (wait && std::ranges::find(wait->requested, robot.robot_id) != wait->requested.end()) ||
            !status || !stopped_on_node(*status, graph, robot.last_node_id)) continue;
        if (std::ranges::any_of(active, [&](const Mission* mission) {
                return mission->requested_robot_id == robot.robot_id && !mission->finished();
            })) continue;
        idle.push_back(robot.robot_id);
    }
    if (idle.empty()) return false;
    // Не тратим единственный поиск за такт на робота, который занят другой миссией.
    if (allowed.granted && !allowed.detour && !std::ranges::contains(idle, allowed.blocking_robot)) return false;
    searched = true;
    const auto protection = departure_protection(graph, active, {}, true);
    const auto proposal = traffic::plan_transit_yield(graph, *router, timed->grant_window,
        {occupants, held, protection.goals, protection.exits, protection.passages}, wanted, idle, budget);
    if (!proposal || (wait && wait->requested.size() + proposal->moves.size() > 2)) return false;

    const auto& first = proposal->moves.front();
    // Сравнение по времени допускает переезд. Общий срок относится ко всей
    // уступке на этой границе и сохраняется при новых State и после рестарта.
    const auto until = wait ? wait->until_ms :
        now + static_cast<std::int64_t>(traffic::TransitYield::max_wait_seconds * 1000);
    Mission move;
    std::random_device nonce;
    move.id = std::format("fms-yield-{:08x}{:08x}", nonce(), nonce());
    move.name = "Clear transit route for " + waiting.id;
    move.map_id = graph.map_id;
    move.priority = waiting.priority;
    move.requested_robot_id = first.robot;
    move.yield_from = graph.nodes[first.route.nodes.front()].id;
    move.steps.push_back({graph.nodes[first.route.nodes.back()].id});
    move.step_states.resize(1);
    move.updated_at_ms = move.created_at_ms = now;
    move.transit_yield = TransitYieldContext{waiting.id, current.key, revision, until};

    if (!wait) wait = Plan::TransitWait{current.key, revision, until, {}, {}};
    wait->requested.push_back(first.robot);
    wait->move = move.id;
    detour_waits_.erase(waiting.id);
    creating_transit_yield_ = true;
    spdlog::info("[traffic] {} waits for transit yield {} from {} to {} ({} moves, {:.2f}s to clear, {:.2f}s direct)",
                 waiting.id, first.robot, move.yield_from, move.steps.front().node_id,
                 proposal->moves.size(), proposal->seconds, direct);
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
    return true;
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
