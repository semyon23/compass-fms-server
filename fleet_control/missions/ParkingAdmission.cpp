#include "missions/MissionRunner.hpp"
#include "missions/WorkPoint.hpp"

#include "traffic/ParkingExit.hpp"

#include <algorithm>
#include <format>
#include <utility>
#include <spdlog/spdlog.h>

std::size_t MissionRunner::next_moving_step(const Plan& plan, std::size_t step) {
    auto next = step + 1;
    // Между двумя движениями могут быть действия на одном узле.
    while (next < plan.routes.size() && plan.routes[next].size() == 1) ++next;
    return next;
}

bool MissionRunner::reaches_step_end(const Plan& plan, std::size_t step, const traffic::ProtectedRoute& base,
                                     const fms::dispatch::v1::ExtendMissionRequest* extension) {
    if (step >= plan.routes.size() || plan.routes[step].empty() || base.nodes.empty()) return false;
    auto total = plan.routes[step].size();
    if (extension && extension->has_replace_tail() && extension->move_node_id() == std::format("s{}", step)) {
        const auto& tail = extension->replace_tail();
        total = static_cast<std::size_t>(tail.from_index()) + 1 + tail.nodes_size();
    }
    return base.nodes.size() == total;
}

bool MissionRunner::stop_admitted(const Mission& mission, Plan& plan, std::size_t step,
                                  std::uint32_t position, bool finishes_step, bool log_denial) {
    const auto* graph = maps_.find(mission.map_id);
    auto* router = maps_.router(mission.map_id);
    if (!graph || !router || plan.traffic_version != graph->version ||
        step >= plan.routes.size() || step >= mission.steps.size() || position >= graph->nodes.size()) return false;

    const auto deny = [&](std::string reason) {
        if (log_denial && reason != plan.stop_wait_reason) {
            spdlog::info("[traffic] mission {}: {}", mission.id, reason);
            plan.stop_wait_reason = std::move(reason);
        }
        return false;
    };

    const auto own_base = traffic_routes_.find(mission.robot_id);
    const auto own_extension = extensions_.find(mission.id);
    const auto* own_command = own_extension == extensions_.end() ? nullptr : &own_extension->second.request();
    const bool issued = own_base != traffic_routes_.end() &&
        own_base->second.key == std::format("{}/{}/s{}", mission.id, journal_attempt(mission.id), step) &&
        reaches_step_end(plan, step, own_base->second, own_command) && own_base->second.nodes.back() == position;
    if (finishes_step && !point_entry(mission, plan, step, issued)) {
        return deny(std::format("point {} waits for its turn or confirmed unloading", graph->nodes[position].id));
    }

    const auto active = missions_.active();
    const auto occupants = traffic_availability_->traffic_occupants();
    std::vector<std::uint32_t> parked;
    for (const auto& occupant : occupants) {
        if (occupant.robot == mission.robot_id || occupant.map != graph->map_id ||
            !occupant.stationary || occupant.has_mission) continue;
        if (const auto node = graph->find_node(occupant.node)) parked.push_back(*node);
    }
    std::vector<std::uint32_t> reserved_parking;
    for (const auto& [robot, route] : traffic_routes_) {
        if (robot != mission.robot_id && route.map == graph->map_id && route.version == graph->version &&
            route.terminal_parking && !route.nodes.empty()) reserved_parking.push_back(route.nodes.back());
    }

    const auto next = finishes_step ? next_moving_step(plan, step) : step;
    const bool parking = next == plan.routes.size();
    const bool move_queue = work_point::move_only(mission);
    const bool queue_stop = finishes_step && move_queue;
    if (queue_stop && parking && !issued && std::ranges::any_of(active, [&](const Mission* peer) {
            return work_point::same_move_queue(mission, step, *peer);
        }) && !point_departure_path(*graph, position, mission.robot_id, active, occupants)) {
        return deny(std::format("work point {} waits for a clear departure", graph->nodes[position].id));
    }
    if (!parking && !reserved_parking.empty()) {
        // Пока будущая стоянка только зарезервирована, не выдаём прибытие
        // к точке ожидания, если этот резерв отрезает доступный сейчас выезд.
        if (plan.routes[next].empty()) return false;
        const auto goal = graph->find_node(plan.routes[next].back());
        if (!goal) return false;
        // Общую цель несколько роботов занимают по очереди через обычный допуск.
        auto occupied = parked;
        std::erase(occupied, *goal);
        const traffic::ParkingContinuation departure{position, *goal};
        if (traffic::parking_exit_available(*router, departure, occupied)) {
            for (const auto node : reserved_parking) {
                if (node != *goal) occupied.push_back(node);
            }
            if (!traffic::parking_exit_available(*router, departure, occupied)) {
                return deny(std::format("arrival at {} waits for exit to {}", graph->nodes[position].id,
                                        graph->nodes[*goal].id));
            }
        }
    }

    // В конце любой выдачи робот может остаться ждать. Проверяем этот узел
    // так же, как конечную парковку, для уже разрешённых продолжений соседей.
    parked.insert(parked.end(), reserved_parking.begin(), reserved_parking.end());
    const auto* planner = maps_.timed_detour(mission.map_id);
    // За время создания служебной миссии сосед мог занять выбранный проезд.
    // Перепроверяем именно назначенную точку до резервирования последнего ребра.
    if (parking && !issued && !mission.yield_from.empty() && !mission.transit_yield &&
        planner && planner->grant_window.inside_corridor(position)) {
        const auto from = graph->find_node(mission.yield_from);
        if (!from || !point_departure_path(*graph, *from, mission.robot_id, active, occupants, {}, position))
            return deny(std::format("work point exit to {} is no longer clear", graph->nodes[position].id));
    }
    const auto access = finishes_step && planner ? planner->grant_window.single_access(position) : std::nullopt;
    const auto goal_here = plan.routes[step].empty() ? std::nullopt : graph->find_node(plan.routes[step].back());
    const auto preserves_exit = [&] {
        if (!planner || !goal_here) return true;
        if (planner->grant_window.single_access(*goal_here) == position) return false;
        auto occupied = parked;
        std::erase(occupied, *goal_here);
        const auto& window = planner->grant_window;
        if (!work_point::departure(*graph, *router, window, *goal_here, occupied, {}, {})) return true;
        occupied.push_back(position);
        return work_point::departure(*graph, *router, window, *goal_here, occupied, {}, {}).has_value();
    };
    const bool work_stop = mission.yield_from.empty() &&
        (move_queue || step + 1 == mission.steps.size() || !mission.steps[step].actions.empty());
    if (!finishes_step && goal_here && work_stop) {
        const auto held_goal = std::ranges::find_if(traffic_routes_, [&](const auto& entry) {
            const auto& [robot, route] = entry;
            return robot != mission.robot_id && route.map == graph->map_id && route.version == graph->version &&
                route.reached < route.nodes.size() && (route.nodes[route.reached] == *goal_here ||
                    (route.terminal_parking && route.nodes.back() == *goal_here));
        });
        const bool occupied_goal = held_goal != traffic_routes_.end() ||
            std::ranges::find(parked, *goal_here) != parked.end();
        const std::string* first_robot = nullptr;
        if (move_queue) {
            first_robot = held_goal != traffic_routes_.end() ? &held_goal->first : nullptr;
            if (!first_robot && occupied_goal) {
                const auto owner = std::ranges::find_if(occupants, [&](const auto& other) {
                    return other.robot != mission.robot_id && other.stationary &&
                        other.map == graph->map_id && other.node == graph->nodes[*goal_here].id;
                });
                if (owner != occupants.end()) first_robot = &owner->robot;
            }
            if (!first_robot) {
                const auto* first = point_queue(mission, step, active).first;
                if (first != &mission && !first->robot_id.empty()) first_robot = &first->robot_id;
            }
        }
        // Проезд нужен и после закрытия первой миссии, пока робот ещё стоит в точке.
        if ((occupied_goal || first_robot || !work_point::drop_source(mission.steps[step]).empty()) && !preserves_exit()) {
            return deny(std::format("waiting at {} would close the work point exit", graph->nodes[position].id));
        }
        // Допускаем подъезд, только когда после новой остановки первому
        // остаётся проверенный выезд. Уже занятый выезд тоже требует ожидания.
        if (first_robot &&
            !point_departure_path(*graph, *goal_here, *first_robot, active, occupants,
                                  traffic::ProjectedStop{mission.robot_id, position})) {
            return deny(std::format("waiting at {} would close the work point exit", graph->nodes[position].id));
        }
    }
    const bool reserved_parking_here = parking && access && own_base != traffic_routes_.end() &&
        own_base->second.map == graph->map_id && own_base->second.version == graph->version &&
        own_base->second.terminal_parking && !own_base->second.nodes.empty() &&
        own_base->second.nodes.back() == position &&
        own_base->second.key == std::format("{}/{}/s{}", mission.id, journal_attempt(mission.id), step);
    bool shared_visit = false;
    std::vector<traffic::ParkingContinuation> continuations;
    std::vector<const Mission*> owners;
    for (const auto* peer : active) {
        if (peer->robot_id == mission.robot_id || peer->map_id != graph->map_id ||
            (peer->state != "RUNNING" && peer->state != "PAUSED" && peer->state != "ASSIGNED")) continue;
        const auto peer_stop = work_point::current_stop(*peer);
        const bool same_goal = peer_stop && peer->steps[*peer_stop].node_id == mission.steps[step].node_id;
        const auto planned = plans_.find(peer->id);
        const auto held = traffic_routes_.find(peer->robot_id);
        if (planned == plans_.end() || held == traffic_routes_.end()) continue;
        const auto& other_plan = planned->second;
        const auto& other_base = held->second;
        const auto other_step = static_cast<std::size_t>(peer->current_step.value_or(0));
        if (other_plan.traffic_version != graph->version || other_base.map != graph->map_id ||
            other_base.version != graph->version || other_base.nodes.empty() ||
            other_base.key != std::format("{}/{}/s{}", peer->id, journal_attempt(peer->id), other_step)) continue;

        const auto pending = extensions_.find(peer->id);
        const auto* command = pending == extensions_.end() ? nullptr : &pending->second.request();
        const bool finishes_other_step = reaches_step_end(other_plan, other_step, other_base, command);
        // Для промежуточного визита нужен выезд и из сквозной точки.
        if (finishes_step && (!parking || access) && !finishes_other_step &&
            other_step < other_plan.routes.size() &&
            !other_plan.routes[other_step].empty() &&
            other_plan.routes[other_step].back() == graph->nodes[position].id) {
            // Ранее выбранная парковка может уже ждать ACK журнала. Этот
            // резерв сохраняет своё место перед новой заявкой на ту же точку.
            // Связанная погрузка ждёт отправителя груза, включая его выезд.
            if (reserved_parking_here || (same_goal && work_point::drop_source(peer->steps[*peer_stop]) == mission.id)) continue;
            if (!parking) {
                shared_visit = true;
                continue;
            }
            // Сосед с той же целью получит свою очередь после выезда первого.
            if (queue_stop && work_point::same_move_queue(mission, step, *peer)) continue;
            const auto other_next = next_moving_step(other_plan, other_step);
            if (other_next < other_plan.routes.size() &&
                traffic::service_departure_clear(*graph, position, *access, other_plan.routes[other_next], {})) {
                return deny(std::format("parking at {} waits for service visit of mission {}",
                                        graph->nodes[position].id, peer->id));
            }
        }
        const auto target_step = finishes_other_step ? next_moving_step(other_plan, other_step) : other_step;
        // Уже выданный подъезд к остановке внутри коридора нуждается в выезде
        // и на первом шаге, в том числе если оба робота хотят на одну точку.
        const bool waits_in_corridor = planner && !finishes_other_step && other_base.nodes.size() > 1 &&
            planner->grant_window.inside_corridor(other_base.nodes.back());
        if ((target_step == 0 && !waits_in_corridor) || target_step >= other_plan.routes.size() ||
            other_plan.routes[target_step].empty()) continue;
        const auto goal = graph->find_node(other_plan.routes[target_step].back());
        if (!goal || (parking && *goal == position && !waits_in_corridor) || *goal == other_base.nodes.back())
            continue;
        const bool waiting_for_point = queue_stop && !finishes_other_step &&
            work_point::same_move_queue(mission, step, *peer);
        continuations.push_back({other_base.nodes.back(), *goal, waiting_for_point});
        owners.push_back(peer);
    }
    if (shared_visit) {
        const auto unavailable = [&] {
            return deny(std::format("service visit at {} waits for a clear departure", graph->nodes[position].id));
        };
        const auto& nodes = plan.routes[next];
        if (next >= mission.steps.size() || next >= plan.edges.size() ||
            nodes.size() < 2 || nodes.front() != graph->nodes[position].id ||
            plan.edges[next].size() != nodes.size() - 1) return unavailable();

        traffic::ProtectedRoute departure{
            mission.robot_id, std::format("{}/{}/s{}", mission.id, journal_attempt(mission.id), next),
            graph->map_id, graph->version, {}, {}, 0
        };
        departure.nodes.reserve(nodes.size());
        departure.edges.reserve(plan.edges[next].size());
        for (const auto& id : nodes) {
            const auto node = graph->find_node(id);
            if (!node) return unavailable();
            departure.nodes.push_back(*node);
        }
        for (const auto& id : plan.edges[next]) {
            const auto edge = graph->edge_index.find(id);
            if (edge == graph->edge_index.end()) return unavailable();
            departure.edges.push_back(edge->second);
        }
        // Здесь доказываем возможность выезда. Резерв создаст следующий шаг
        // после подтверждения State и повторной проверки обстановки.
        const bool allow_detour = can_replan_actions(mission.steps[next].actions);
        const auto protection = planner && allow_detour
            ? departure_protection(*graph, active, mission.robot_id) : DepartureProtection{};
        std::optional<traffic::TrafficPassages> passages;
        const auto can_wait = [&](std::uint32_t node) {
            if (std::ranges::find(protection.goals, node) != protection.goals.end()) return false;
            if (!passages) {
                auto on_map = active;
                std::erase_if(on_map, [&](auto* peer) { return peer->map_id != graph->map_id; });
                if (std::ranges::any_of(on_map, [&](auto* peer) {
                        return peer->state != "QUEUED" && !is_next(peer->id) && !plans_.contains(peer->id);
                    })) return false;
                passages.emplace(traffic_passages(on_map));
            }
            return passages->can_wait(graph->map_id, graph->nodes[node].id, mission.robot_id);
        };
        std::optional<traffic::ServiceDepartureLimits> limits;
        if (planner && allow_detour)
            limits.emplace(traffic::ServiceDepartureLimits{planner->grant_window, parked, protection.exits, can_wait});
        if (!traffic::service_departure_route(*graph, *router, departure, access, occupants,
                                              traffic_routes_, allow_detour, limits ? &*limits : nullptr))
            return unavailable();
    }
    if (const auto blocked = traffic::parking_blocks_exit(*router, position, parked, continuations)) {
        const auto& continuation = continuations[*blocked];
        return deny(std::format("{} at {} would close the exit from {} to {} for mission {}",
            parking ? "parking" : "waiting", graph->nodes[position].id, graph->nodes[continuation.from].id,
            graph->nodes[continuation.goal].id, owners[*blocked]->id));
    }

    return true;
}
