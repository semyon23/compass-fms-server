#include "missions/MissionRunner.hpp"
#include "assignment/StartForecast.hpp"

#include "fleet/Availability.hpp"
#include "missions/WorkPoint.hpp"

#include <algorithm>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/detached.hpp>
#include <format>
#include <google/protobuf/util/time_util.h>
#include <spdlog/spdlog.h>

const Mission* MissionRunner::drop_document(const std::string& id) {
    if (const auto* active = missions_.find(id); active && !missions_.creating(id)) return active;
    const auto saved = drop_documents_.find(id);
    return saved == drop_documents_.end() ? nullptr : &saved->second;
}

bool MissionRunner::point_ready(const Mission& mission, std::size_t step) {
    const auto& id = work_point::drop_source(mission.steps[step]);
    if (id.empty()) return true; // Независимую погрузку подают, когда груз готов.
    const auto* source = drop_document(id);
    return source && work_point::supplies(*source, mission, step, true);
}

bool MissionRunner::drop_departed(const Mission& mission, const Graph& graph, std::size_t step) {
    const auto& id = work_point::drop_source(mission.steps[step]);
    if (id.empty()) return true;
    const auto* source = drop_document(id);
    if (!source || source->robot_id == mission.robot_id) return false;
    const auto* robot = traffic_availability_->live_status(source->robot_id, mission_stream_instance_);
    const auto* timed = maps_.timed_detour(graph.map_id);
    const auto goal = graph.find_node(mission.steps[step].node_id);
    if (!robot || !robot->localized() || !robot->has_pose() || !timed || !goal) return false;

    std::optional<std::uint32_t> actual;
    if (robot->pose().map_id() == graph.map_id) {
        actual = graph.find_node(robot->last_node_id());
        if (!actual) return false;
    }
    std::span<const std::uint32_t> remaining;
    const auto held = traffic_routes_.find(source->robot_id);
    if (held != traffic_routes_.end() && held->second.map == graph.map_id) {
        const auto& base = held->second;
        if (base.version != graph.version || base.reached >= base.nodes.size()) return false;
        remaining = std::span(base.nodes).subspan(base.reached);
    }
    return work_point::approach_cleared(timed->grant_window, graph.arrival_nodes(*goal), actual, remaining);
}

void MissionRunner::refresh_drop_documents(std::span<Mission* const> active) {
    std::set<std::string_view> needed;
    for (const auto* mission : active) {
        for (const auto& step : mission->steps) {
            const auto& id = work_point::drop_source(step);
            if (!id.empty()) needed.insert(id);
        }
    }
    std::erase_if(drop_documents_, [&](const auto& entry) { return !needed.contains(entry.first); });
    std::erase_if(drop_lookup_due_, [&](const auto& entry) { return !needed.contains(entry.first); });
    const auto now = std::chrono::steady_clock::now();
    for (auto id : needed) {
        if (drop_lookups_.size() == 8) break;
        const std::string key(id);
        if (drop_document(key) || drop_lookups_.contains(key) || drop_lookup_due_[key] > now) continue;
        drop_lookups_.insert(key);
        asio::co_spawn(io_context_, read_drop_document(key), asio::detached);
    }
}

asio::awaitable<void> MissionRunner::read_drop_document(std::string id) {
    try {
        auto [status, mission] = co_await missions_.get(id);
        if (status.ok() && mission && mission->finished()) {
            drop_documents_.insert_or_assign(id, std::move(*mission));
            if (on_work_point_change) on_work_point_change();
        }
    } catch (const std::exception& error) {
        spdlog::warn("[traffic] cannot read drop mission {}: {}", id, error.what());
    }
    drop_lookup_due_[id] = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    drop_lookups_.erase(id);
}

void MissionRunner::observe_point_arrival(const Mission& mission, Plan& plan, std::size_t step) const {
    if (!work_point::move_only(mission)) return;
    const auto* graph = maps_.find(mission.map_id);
    const auto* planner = maps_.timed_detour(mission.map_id);
    const auto* state = graph ? confirmed_boundary(mission, plan, step, *graph) : nullptr;
    if (state && planner && step < plan.routes.size()) {
        const auto position = plan.boundary_position(step);
        const auto& route = plan.routes[step];
        if (position.node_index < route.size() && work_point::final_approach(
                *graph, planner->grant_window, std::span(route).subspan(position.node_index))) {
            // Dispatch ставит эту отметку при получении подтверждённого VDA State.
            const auto at = google::protobuf::util::TimeUtil::TimestampToMilliseconds(state->last_state_at());
            plan.point_arrival.observe(position, mission_stream_epoch_, at);
            return;
        }
    }
    plan.point_arrival.reset();
}

work_point::QueuePosition MissionRunner::point_queue_position(const Mission& mission, std::size_t step) const {
    if (!work_point::move_only(mission) ||
        step != static_cast<std::size_t>(mission.current_step.value_or(0))) return {};
    const auto found = plans_.find(mission.id);
    const auto* graph = maps_.find(mission.map_id);
    if (found == plans_.end() || !graph || found->second.traffic_version != graph->version) return {};
    const auto& plan = found->second;

    // Учитываем и команду въезда, которая уже держит резерв, но ещё ждёт журнал.
    const auto base = traffic_routes_.find(mission.robot_id);
    if (base != traffic_routes_.end() && base->second.map == graph->map_id && base->second.version == graph->version &&
        base->second.key == std::format("{}/{}/s{}", mission.id, journal_attempt(mission.id), step)) {
        const auto extension = extensions_.find(mission.id);
        const auto* request = extension == extensions_.end() ? nullptr : &extension->second.request();
        if (reaches_step_end(plan, step, base->second, request)) return {.issued = true};
    }
    if (mission.state != "RUNNING" || step >= plan.progress.size()) return {};
    const auto at = plan.point_arrival.at(plan.boundary_position(step), mission_stream_epoch_);
    if (!at || !confirmed_boundary(mission, plan, step, *graph)) return {};
    return {.arrived_at = at};
}

work_point::QueueChoice MissionRunner::point_queue(const Mission& mission, std::size_t step,
                                                   std::span<Mission* const> active) const {
    return work_point::first_move(mission, step, active,
        [this](const Mission& peer, std::size_t peer_step) { return point_queue_position(peer, peer_step); });
}

bool MissionRunner::rolling_point_entry(const Graph& graph, const Mission& mission, std::size_t step,
                                        std::span<Mission* const> active) const {
    const auto* planner = maps_.timed_detour(graph.map_id);
    if (!planner || !traffic_ready()) return false;
    // У каждого участника сверяем State, план и резерв одной попытки.
    const auto approach = [&](const Mission& m, std::size_t s) -> std::optional<work_point::EntryPath> {
        const auto p = plans_.find(m.id);
        const auto r = traffic_routes_.find(m.robot_id);
        if (m.state != "RUNNING" || !m.current_step || *m.current_step != s ||
            p == plans_.end() || r == traffic_routes_.end() || extensions_.contains(m.id)) return {};
        const auto& plan = p->second;
        const auto& base = r->second;
        if (plan.status_instance != mission_stream_instance_ || plan.traffic_version != graph.version ||
            base.map != graph.map_id || base.version != graph.version || base.reached >= base.nodes.size() ||
            base.key != std::format("{}/{}/s{}", m.id, journal_attempt(m.id), s) ||
            s >= plan.progress.size() || s >= plan.routes.size()) return {};
        const auto& progress = plan.progress[s];
        const auto& route = plan.routes[s];
        const auto* state = traffic_availability_->live_status(m.robot_id, mission_stream_instance_);
        if (!state || progress.last_node_index() != base.reached || progress.released_nodes() != base.nodes.size() ||
            progress.total_nodes() != route.size() || base.nodes.size() >= route.size() ||
            progress.revision() != progress.confirmed_revision() || !progress.update_rejected().empty() ||
            !recovery_assessment::matches_move(*state, m.id, s, progress)) return {};
        for (auto i = base.reached; i < base.nodes.size(); ++i)
            if (base.nodes[i] >= graph.nodes.size() || graph.nodes[base.nodes[i]].id != route[i]) return {};
        if (&m == &mission && !ready_to_cross(m, plan, s, graph, base)) return {};
        return work_point::EntryPath{std::span(route).subspan(base.reached),
                                     base.nodes.size() - base.reached, state->driving()};
    };
    const auto lead = approach(mission, step);
    if (!lead || lead->released != 2 || !lead->driving) return false;
    std::vector<work_point::EntryPath> peers;
    std::vector<Mission*> others;
    for (auto* peer : active) {
        if (peer == &mission || peer->map_id != graph.map_id || peer->state == "QUEUED" || is_next(peer->id)) continue;
        if (!plans_.contains(peer->id)) return false;
        if (!work_point::same_move_queue(mission, step, *peer)) {
            others.push_back(peer);
            continue;
        }
        const auto s = *work_point::current_stop(*peer);
        const auto entry = approach(*peer, s);
        if (!entry || point_queue_position(*peer, s).arrived_at) return false;
        peers.push_back(*entry);
    }
    // Заявки вне очереди сохраняют силу, включая неподтверждённые замены пути.
    std::optional<traffic::TrafficPassages> outside;
    return work_point::rolling_entry(graph, planner->grant_window, *lead, peers, [&](auto node) {
        if (!outside) outside.emplace(traffic_passages(others));
        return outside->can_wait(graph.map_id, node, mission.robot_id);
    });
}

bool MissionRunner::point_entry(const Mission& mission, const Plan& plan, std::size_t step, bool issued,
                                PointCheck check) {
    const auto* graph = maps_.find(mission.map_id);
    if (!graph) return false;
    if (!issued && work_point::move_only(mission)) {
        const auto active = missions_.active();
        const auto queue = point_queue(mission, step, active);
        // Запись о прибытии создаёт только подтверждённая остановка.
        if (!queue.allows_entry(mission, queue.contested && confirmed_boundary(mission, plan, step, *graph)) &&
            (check != PointCheck::Rolling || !rolling_point_entry(*graph, mission, step, active)))
            return false;
    }
    // Dispatch запускает следующие действия на том же месте сам.
    // Проверяем их до выдачи разрешения на первое прибытие в эту точку.
    for (auto i = step; i < next_moving_step(plan, step); ++i) {
        if (!point_ready(mission, i) || !drop_departed(mission, *graph, i)) return false;
    }
    if (work_point::move_only(mission)) {
        const auto goal = graph->find_node(mission.steps[step].node_id);
        if (!goal) return false;
        const auto arrivals = graph->arrival_nodes(*goal);
        // У логической станции могут быть разные физические точки подъезда.
        if (arrivals.size() > 1) {
            for (const auto& other : traffic_availability_->traffic_occupants()) {
                if (other.robot == mission.robot_id || other.map != graph->map_id) continue;
                const auto actual = graph->find_node(other.node);
                if (actual && std::ranges::find(arrivals, *actual) != arrivals.end()) return false;
                const auto held = traffic_routes_.find(other.robot);
                if (held == traffic_routes_.end() || held->second.map != graph->map_id) continue;
                const auto& base = held->second;
                if (base.version != graph->version || base.reached >= base.nodes.size() ||
                    std::ranges::any_of(std::span(base.nodes).subspan(base.reached), [&](auto node) {
                        return std::ranges::find(arrivals, node) != arrivals.end();
                    })) return false;
            }
        }
    }
    return true;
}

bool MissionRunner::allows_local_start(const Graph& graph, routing::Router& router,
                                       const assignment::StartForecast& plan) {
    const auto* planner = maps_.timed_detour(graph.map_id);
    if (!planner || !traffic_ready()) return false;
    const auto active = missions_.active();
    const auto fleet = traffic_availability_->traffic_occupants();
    const auto protection = departure_protection(graph, active, plan.starts.front().robot);
    std::optional<traffic::TrafficPassages> passages;
    const auto result = assignment::review_start(graph, router, planner->grant_window,
        {fleet, traffic_routes_, protection.goals, protection.exits}, plan,
        [&](auto robot, auto node) { return departure_stop_free(graph, robot, node, active, passages); });
    return result == assignment::ForecastResult::Clear || result == assignment::ForecastResult::Following;
}

bool MissionRunner::work_point_assignment(const Mission& mission, const Graph& graph,
                                          const std::string& robot, std::uint32_t from,
                                          std::optional<routing::Route>* follow_up, bool require_exit) {
    const auto* status = traffic_availability_->live_status(robot);
    if (!status || !work_point::load_fits(mission, *status)) return false;
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        const auto& id = work_point::drop_source(mission.steps[i]);
        if (id.empty()) continue;
        const auto* source = drop_document(id);
        if (!source || source->robot_id.empty() || source->robot_id == robot ||
            !work_point::supplies(*source, mission, i, source->finished())) return false;
    }

    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        const auto target = graph.find_node(mission.steps[i].node_id);
        if (!target) break;
        const auto arrivals = graph.arrival_nodes(*target);
        if (std::ranges::find(arrivals, from) == arrivals.end()) break;
        if (!stopped_on_node(*status, graph, graph.nodes[from].id) || !point_ready(mission, i) ||
            !drop_departed(mission, graph, i)) return false;
        const auto active = missions_.active();
        const auto* visit = missions_.last_visit(robot);
        const bool move_only = work_point::move_only(mission);
        if (move_only && point_queue(mission, i, active).first != &mission)
            return false;
        // При дополнительном обгоне выезд нужен даже без предыдущего визита.
        if (!(require_exit && i == 0) && !work_point::already_served(mission, i, visit, active)) continue;
        if (i != 0 || !move_only || !traffic_ready(mission.id) || status->paused() ||
            !traffic_availability_->live_status(robot, mission_stream_instance_)) return false;

        // При обычном назначении проверяем также ожидание на месте.
        // Для дополнительного обгона выезд должен быть свободен сразу.
        auto* router = maps_.router(graph.map_id);
        const auto* planner = maps_.timed_detour(graph.map_id);
        if (!router || !planner) return false;
        const auto occupants = traffic_availability_->traffic_occupants();
        const auto protection = departure_protection(graph, active, robot, !require_exit);
        const work_point::OnSiteWait wait{active, protection.passages,
            [&](const traffic::ProtectedRoute& peer) {
                // Сверяем принятый заказ по штатному State. ETA здесь не нужен.
                return detour_observation(graph, peer, planner->forecast, now_ms(),
                                          traffic::DetourTiming::state_interval);
            }};
        std::optional<traffic::TrafficPassages> passages;
        auto route = work_point::follow_up_route(mission, graph, *router, planner->grant_window, from, robot,
            {occupants, traffic_routes_, protection.goals, protection.exits},
            [&](auto node) { return departure_stop_free(graph, robot, node, active, passages, mission.id); },
            require_exit ? nullptr : &wait);
        if (!route) return false;
        if (follow_up) *follow_up = std::move(route);
    }
    return true;
}

std::optional<routing::Route> MissionRunner::point_departure_path(const Graph& graph, std::uint32_t from,
    const std::string& robot, std::span<Mission* const> active, std::span<const traffic::TrafficOccupant> occupants,
    std::optional<std::uint32_t> destination, const Mission* guest) {
    auto* router = maps_.router(graph.map_id);
    const auto* planner = maps_.timed_detour(graph.map_id);
    if (!router || !planner) return {};

    // Для стоянки на путевой точке нужны маршруты всего парка, включая
    // ещё не подтверждённые замены. Без них остаётся обычная проверка.
    const bool check_near = traffic_ready();
    if (destination && !check_near) return {};
    const auto protection = departure_protection(graph, active, robot, check_near);
    work_point::NearbyExit nearby{protection.passages, destination};
    // Учитываем следующий шаг только при выборе стоянки. Повторный допуск
    // уже созданного переезда не может подменить его цель.
    if (check_near && guest && !destination) {
        const auto plan = plans_.find(guest->id);
        const auto base = traffic_routes_.find(guest->robot_id);
        if (plan != plans_.end() && base != traffic_routes_.end() &&
            plan->second.traffic_version == graph.version && plan->second.status_instance == mission_stream_instance_)
            nearby.visit = work_point::service_visit(graph, from, *guest, journal_attempt(guest->id),
                                                      base->second, plan->second.routes);
    }
    return work_point::departure_with_traffic(graph, *router, planner->grant_window, from, robot,
        {occupants, traffic_routes_, protection.goals, protection.exits}, {}, check_near ? &nearby : nullptr);
}

MissionRunner::DepartureProtection MissionRunner::departure_protection(const Graph& graph,
    std::span<Mission* const> active, std::string_view departing_robot, bool record_passages) const {
    DepartureProtection result;
    // Эти узлы исключаются из стоянок. Проезд по ним проверяется по резервам.
    result.goals = work_point::remaining_arrival_nodes(graph, active, departing_robot);
    for (const auto* mission : active) {
        if (mission->map_id != graph.map_id || mission->robot_id == departing_robot) continue;
        const auto step = static_cast<std::size_t>(mission->current_step.value_or(0));
        if (step >= mission->steps.size()) continue;
        const auto plan = plans_.find(mission->id);
        const auto held = traffic_routes_.find(mission->robot_id);
        if (plan == plans_.end() || held == traffic_routes_.end() || plan->second.traffic_version != graph.version ||
            held->second.map != graph.map_id || step >= plan->second.routes.size() ||
            plan->second.routes[step].empty() || held->second.nodes.empty()) continue;
        if (const auto goal = graph.find_node(plan->second.routes[step].back())) {
            const auto anchor = held->second.nodes.back();
            if (anchor != *goal) result.exits.push_back({anchor, *goal, false, mission->robot_id});
        }
        if (!record_passages || step >= plan->second.edges.size() || step >= plan->second.progress.size()) continue;
        const auto append_passage = [&](const std::string& id) {
            const auto edge = graph.edge_index.find(id);
            if (edge != graph.edge_index.end()) result.passages.push_back({mission->robot_id, edge->second});
        };
        // Для временной стоянки на путевой точке учитываем текущий маршрут
        // соседа и ещё не подтверждённую замену его хвоста.
        const auto edges = std::span(plan->second.edges[step]);
        const auto reached = std::min<std::size_t>(edges.size(), plan->second.progress[step].last_node_index());
        for (const auto& edge : edges.subspan(reached)) append_passage(edge);
        const auto pending = extensions_.find(mission->id);
        if (pending == extensions_.end()) continue;
        const auto& request = pending->second.request();
        if (request.has_replace_tail() && request.move_node_id() == std::format("s{}", step))
            for (const auto& edge : request.replace_tail().edges()) append_passage(edge.edge_id());
    }
    return result;
}

std::optional<yielding::Request> MissionRunner::point_departure() {
    const bool was_waiting = waiting_for_point_departure_;
    waiting_for_point_departure_ = false;
    if (!traffic_ready()) return {};
    const auto active = missions_.active();
    if (active.empty()) return {};
    std::map<std::pair<std::string_view, std::string_view>, const Mission*> waiting;
    std::map<std::string_view, const Mission*> blocked_exit;
    std::set<std::string_view> already_leaving;
    for (const auto* mission : active) {
        if (!mission->yield_from.empty()) already_leaving.insert(mission->requested_robot_id);
        const auto step = work_point::current_stop(*mission);
        const auto* graph = maps_.find(mission->map_id);
        if (!step || !graph || !point_ready(*mission, *step)) continue;
        const auto node = graph->find_node(mission->steps[*step].node_id);
        if (!node) continue;
        const auto arrivals = graph->arrival_nodes(*node);
        for (auto arrival : arrivals) {
            auto [entry, inserted] = waiting.try_emplace({graph->map_id, graph->nodes[arrival].id}, mission);
            if (inserted) continue;
            const auto peer_step = work_point::current_stop(*entry->second);
            if (peer_step && work_point::before(*mission, *entry->second,
                    point_queue_position(*mission, *step), point_queue_position(*entry->second, *peer_step)))
                entry->second = mission;
        }
        const auto& source_id = work_point::drop_source(mission->steps[*step]);
        const auto* source = source_id.empty() ? nullptr : drop_document(source_id);
        const auto* from = source ? traffic_availability_->live_status(source->robot_id) : nullptr;
        const auto* planner = maps_.timed_detour(mission->map_id);
        if (from && planner && from->has_pose() && from->pose().map_id() == graph->map_id) {
            const auto actual = graph->find_node(from->last_node_id());
            if (actual && std::ranges::any_of(arrivals, [&](auto arrival) {
                    return planner->grant_window.single_access(arrival) == actual;
                })) blocked_exit.try_emplace(source->robot_id, mission);
        }
    }
    if (waiting.empty()) return {};
    const auto busy = missions_.busy_robots();
    const auto occupants = traffic_availability_->traffic_occupants();
    for (const auto& robot : traffic_availability_->idle_robots()) {
        const auto work = waiting.find({robot.map_id, robot.last_node_id});
        const auto blocks_exit = blocked_exit.find(robot.robot_id);
        if ((work == waiting.end() && blocks_exit == blocked_exit.end()) ||
            busy.contains(robot.robot_id) || already_leaving.contains(robot.robot_id)) continue;
        const auto* graph = maps_.find(robot.map_id);
        if (!graph) continue;
        const auto from = graph->find_node(robot.last_node_id);
        const auto* observed = traffic_availability_->live_status(robot.robot_id);
        if (!from || !observed || !stopped_on_node(*observed, *graph, robot.last_node_id)) continue;

        const auto* next = work == waiting.end() ? blocks_exit->second : work->second;
        if (next->state == "QUEUED" && (next->requested_robot_id.empty() || next->requested_robot_id == robot.robot_id) &&
            work_point_assignment(*next, *graph, robot.robot_id, *from)) continue;

        const auto path = point_departure_path(*graph, *from, robot.robot_id, active, occupants, {}, next);
        if (!path) {
            if (!was_waiting && !waiting_for_point_departure_) {
                spdlog::info("[traffic] robot {} waits for a free parking spot to clear work point {}",
                             robot.robot_id, robot.last_node_id);
            }
            waiting_for_point_departure_ = true;
            continue;
        }

        return yielding::Request{robot.map_id, next->priority, robot.robot_id, robot.last_node_id,
                                 graph->nodes[path->nodes.back()].id, std::nullopt};
    }
    return {};
}
