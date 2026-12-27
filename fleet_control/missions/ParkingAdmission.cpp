#include "missions/MissionRunner.hpp"
#include "missions/WorkPoint.hpp"

#include "traffic/ParkingExit.hpp"

#include <algorithm>
#include <deque>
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

// Учитываем ещё не подтверждённые замены хвостов. При неполном снимке не сокращаем выезд.
bool MissionRunner::departure_stop_free(const Graph& graph, std::string_view robot, std::uint32_t node,
    std::span<Mission* const> active, std::optional<traffic::TrafficPassages>& passages,
    std::string_view starting) const {
    if (!passages) {
        std::vector<Mission*> on_map;
        for (auto* peer : active) {
            // У назначаемой миссии ещё нет плана до AddMission.
            if (peer->map_id != graph.map_id || peer->id == starting) continue;
            if (peer->state != "QUEUED" && !is_next(peer->id) && !plans_.contains(peer->id)) return false;
            on_map.push_back(peer);
        }
        passages.emplace(traffic_passages(on_map));
    }
    return passages->can_wait(graph.map_id, graph.nodes[node].id, robot);
}

// Одинаковые ограничения при выдаче въезда и при проверке соседней base.
std::optional<traffic::RequiredDeparture> MissionRunner::required_departure(
    const Graph& graph, const Mission& mission, const Plan& plan, std::size_t step,
    std::span<Mission* const> active, std::span<const std::uint32_t> parked,
    DepartureProtection& protection, std::optional<traffic::TrafficPassages>& passages) {
    const auto* planner = maps_.timed_detour(graph.map_id);
    const auto next = next_moving_step(plan, step);
    if (!planner || next >= plan.routes.size() || next >= mission.steps.size() ||
        next >= plan.edges.size() || plan.routes[step].empty()) return {};
    const auto& nodes = plan.routes[next];
    if (nodes.size() < 2 || nodes.front() != plan.routes[step].back() ||
        plan.edges[next].size() != nodes.size() - 1) return {};
    const auto key = [&](auto i) { return std::format("{}/{}/s{}", mission.id, journal_attempt(mission.id), i); };
    traffic::ProtectedRoute route{mission.robot_id, key(next), graph.map_id, graph.version};
    for (const auto& id : nodes) {
        const auto node = graph.find_node(id);
        if (!node) return {};
        route.nodes.push_back(*node);
    }
    for (const auto& id : plan.edges[next]) {
        const auto edge = graph.edge_index.find(id);
        if (edge == graph.edge_index.end()) return {};
        route.edges.push_back(edge->second);
    }
    const bool detour = can_replan_actions(mission.steps[next].actions);
    if (detour) protection = departure_protection(graph, active, mission.robot_id);
    traffic::ServiceDepartureLimits limits{planner->grant_window, parked, protection.exits, {}};
    if (detour) limits.can_wait = [this, &graph, &mission, &protection, &passages, active](auto node) {
        if (std::ranges::contains(protection.goals, node)) return false;
        return departure_stop_free(graph, mission.robot_id, node, active, passages);
    };
    return traffic::RequiredDeparture{key(step), std::move(route), detour, std::move(limits)};
}

std::vector<std::uint32_t> MissionRunner::terminal_stops(
    const Graph& graph, std::span<const traffic::TrafficOccupant> fleet) const {
    std::vector<std::uint32_t> parked;
    for (const auto& o : fleet)
        if (o.map == graph.map_id && o.stationary && !o.has_mission)
            if (const auto node = graph.find_node(o.node)) parked.push_back(*node);
    for (const auto& [id, r] : traffic_routes_)
        if (r.map == graph.map_id && r.terminal_parking && !r.nodes.empty()) parked.push_back(r.nodes.back());
    return parked;
}

bool MissionRunner::with_joint_exits(const Graph& graph, const std::string& robot,
    const std::function<bool(routing::Router&, std::span<const traffic::TrafficOccupant>,
                             std::span<const traffic::RequiredDeparture>)>& check,
    std::span<const std::string> guards) {
    // Учитываем и команду, которая ещё ждёт записи в журнал.
    const auto active = missions_.active();
    std::set<std::string_view> waiting;
    std::vector<std::pair<const Mission*, std::size_t>> arrivals;
    for (const auto* m : active) {
        if (m->map_id != graph.map_id || (m->state != "RUNNING" && m->state != "PAUSED" &&
            m->state != "ASSIGNED") || is_next(m->id)) continue;
        const auto p = plans_.find(m->id);
        const auto r = traffic_routes_.find(m->robot_id);
        const auto step = static_cast<std::size_t>(m->current_step.value_or(0));
        if (p == plans_.end() || r == traffic_routes_.end() || step >= p->second.routes.size() ||
            p->second.routes[step].empty() || r->second.nodes.empty() || r->second.map != graph.map_id ||
            r->second.key != std::format("{}/{}/s{}", m->id, journal_attempt(m->id), step)) continue;
        const auto ext = extensions_.find(m->id);
        const auto* req = ext == extensions_.end() ? nullptr : &ext->second.request();
        if (!reaches_step_end(p->second, step, r->second, req)) {
            waiting.insert(p->second.routes[step].back());
            // Новый шаг начался с одного узла. Сохраняем выезд из общей
            // точки и для обычной выдачи, и для повторной проверки после БД.
            if (m->robot_id != robot && step && r->second.edges.empty() &&
                !p->second.routes[step - 1].empty() &&
                p->second.routes[step - 1].back() == p->second.routes[step].front())
                arrivals.emplace_back(m, step - 1);
        } else if (m->robot_id != robot && next_moving_step(p->second, step) < p->second.routes.size())
            arrivals.emplace_back(m, step);
    }
    if (guards.empty() && (waiting.empty() || arrivals.empty())) return true;
    auto* router = maps_.router(graph.map_id);
    if (!router) return false;
    const auto fleet = traffic_availability_->traffic_occupants();
    const auto parked = terminal_stops(graph, fleet);

    // Ссылки на снимок действуют только до возврата из check.
    std::deque<DepartureProtection> storage;
    std::optional<traffic::TrafficPassages> passages;
    std::vector<traffic::RequiredDeparture> exits;
    for (const auto& [m, step] : arrivals) {
        const auto& plan = plans_.at(m->id);
        // Ключ въезда остаётся прежним при переходе на следующий шаг.
        if (guards.empty() ? !waiting.contains(plan.routes[step].back())
                           : !std::ranges::contains(guards,
                               std::format("{}/{}/s{}", m->id, journal_attempt(m->id), step))) continue;
        if (plan.traffic_version != graph.version) return false;
        auto exit = required_departure(graph, *m, plan, step, active, parked, storage.emplace_back(), passages);
        if (!exit) return false;
        exits.push_back(std::move(*exit));
    }
    return (exits.empty() && guards.empty()) || check(*router, fleet, exits);
}

traffic::DispatchCheck MissionRunner::check_joint_grant(const Mission& mission, const ExtensionCommand& command) {
    // Проверяем и собственный въезд. У первой команды в группе список
    // защищённых соседей может быть пустым.
    const auto& request = command.request();
    const auto p = plans_.find(mission.id);
    const auto r = traffic_routes_.find(mission.robot_id);
    if (!mission.current_step || *mission.current_step < 0 || p == plans_.end() || r == traffic_routes_.end() ||
        request.move_node_id() != std::format("s{}", *mission.current_step) ||
        r->second.key != std::format("{}/{}/{}", mission.id, journal_attempt(mission.id), request.move_node_id()) ||
        r->second.nodes.empty() || r->second.nodes.size() != request.released_nodes() ||
        r->second.map != mission.map_id || r->second.version != p->second.traffic_version) return {"grant_context"};
    const auto step = static_cast<std::size_t>(*mission.current_step);
    const bool end = reaches_step_end(p->second, step, r->second, &request);
    // Пробные границы не меняют план. Запоминаем выезд только для команды,
    // которая прошла повторный допуск вместе с резервами соседей.
    StopReview review;
    if (!stop_admitted(mission, p->second, step, r->second.nodes.back(), end, true, &review)) return review.check;
    if (!command.protected_arrivals.empty()) {
        const auto* graph = maps_.find(mission.map_id);
        if (!graph || !with_joint_exits(*graph, mission.robot_id, [&](auto& router, auto fleet, auto exits) {
                return traffic::joint_grant_clear(*graph, router, fleet, traffic_routes_, exits, command.protected_arrivals);
            }, command.protected_arrivals)) return {"protected_exit"};
    }
    p->second.stop_wait_reason.clear();
    p->second.service_turn = std::move(review.turn);
    return {};
}

bool MissionRunner::stop_admitted(const Mission& mission, Plan& plan, std::size_t step,
                                  std::uint32_t position, bool finishes_step, bool log_denial,
                                  StopReview* review, PointCheck check) {
    const auto* graph = maps_.find(mission.map_id);
    auto* router = maps_.router(mission.map_id);
    if (!graph || !router || plan.traffic_version != graph->version ||
        step >= plan.routes.size() || step >= mission.steps.size() || position >= graph->nodes.size()) return false;

    const auto deny = [&](std::string reason, std::string_view code = "exit",
                          std::string_view peer = {}, std::string_view from = {}) {
        // Пробный отказ не означает, что робот останется ждать.
        if (review) review->check = {std::string(code), graph->nodes[position].id, std::string(peer), reason};
        if (log_denial) plan.base_wait.note(code, peer, graph->nodes[position].id, from);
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
    if (finishes_step && !point_entry(mission, plan, step, issued, check)) {
        return deny(std::format("point {} waits for its turn or confirmed unloading", graph->nodes[position].id), "point_queue");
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
        if (!from || !point_departure_path(*graph, *from, mission.robot_id, active, occupants, position))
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
            return deny(std::format("waiting at {} would close the work point exit", graph->nodes[position].id),
                        "exit", first_robot ? std::string_view(*first_robot) : std::string_view{}, graph->nodes[*goal_here].id);
        }
        const auto keeps_exit = [&] {
            if (!first_robot) return true;
            if (!planner) return false;
            const bool ready = traffic_ready();
            const auto protection = departure_protection(*graph, active, *first_robot, ready);
            const work_point::NearbyExit nearby{protection.passages};
            return work_point::approach_keeps_exit(*graph, *router, planner->grant_window, *goal_here,
                *first_robot, {occupants, traffic_routes_, protection.goals, protection.exits},
                {mission.robot_id, position}, ready ? &nearby : nullptr,
                [&](const traffic::ProtectedRoute& transit) -> traffic::DetourObservation {
                    // Подтверждение остановки первого и движения второго берём из текущего State.
                    const auto now = now_ms();
                    if (held_goal == traffic_routes_.end() || !fork_peer(*graph, held_goal->second, now).stopped)
                        return {};
                    return detour_observation(*graph, transit, planner->forecast, now);
                });
        };
        if (!keeps_exit()) {
            return deny(std::format("waiting at {} would close the work point exit", graph->nodes[position].id),
                        "exit", first_robot ? std::string_view(*first_robot) : std::string_view{}, graph->nodes[*goal_here].id);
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
        DepartureProtection protection;
        std::optional<traffic::TrafficPassages> passages;
        const auto exit = required_departure(*graph, mission, plan, step, active, parked, protection, passages);
        if (!exit || exit->next.nodes.front() != position) return unavailable();
        const auto path = traffic::service_departure_route(*graph, *router, exit->next, access, occupants,
                                                          traffic_routes_, exit->allow_detour, &exit->limits);
        if (!path) return unavailable();
        // В тупике первое ребро общее. Направление задаёт поворот за ним.
        if (review && exit->allow_detour)
            review->turn = traffic::ServiceTurn{exit->next.key, path->edges.at(access ? 1 : 0)};
    }
    if (const auto blocked = traffic::parking_blocks_exit(*router, position, parked, continuations)) {
        const auto& continuation = continuations[*blocked];
        return deny(std::format("{} at {} would close the exit from {} to {} for mission {}",
            parking ? "parking" : "waiting", graph->nodes[position].id, graph->nodes[continuation.from].id,
            graph->nodes[continuation.goal].id, owners[*blocked]->id), "exit",
            owners[*blocked]->robot_id, graph->nodes[continuation.from].id);
    }

    return true;
}
