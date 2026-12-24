#include "missions/FirstGrant.hpp"

#include "fleet/Availability.hpp"
#include "traffic/EarlyPassage.hpp"
#include "traffic/ParkingExit.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/DepartureComparison.hpp"
#include "traffic/JointBase.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <map>
#include <ranges>
#include <set>
#include <utility>
#include <google/protobuf/util/time_util.h>
#include <spdlog/spdlog.h>

bool MissionRunner::ready_to_cross(const Mission& mission, const Plan& plan, std::size_t step,
                                   const Graph& graph, const traffic::ProtectedRoute& base) const {
    const auto& progress = plan.progress.at(step);
    const auto* robot = traffic_availability_->live_status(mission.robot_id, mission_stream_instance_);
    if (!robot || base.reached >= base.nodes.size() || base.version != graph.version ||
        graph.nodes.at(base.nodes[base.reached]).id != progress.last_node_id() ||
        plan.status_instance != mission_stream_instance_ ||
        progress.revision() != progress.confirmed_revision() || !progress.update_rejected().empty() ||
        progress.released_nodes() != base.nodes.size() || progress.last_node_index() != base.reached ||
        !recovery_assessment::matches_move(*robot, mission.id, step, progress)) return false;
    if (base.reached < base.edges.size()) {
        // Используем только подтверждённый State текущего заказа. Один и тот же
        // предел действует при выборе выдачи и при постановке её в журнал.
        if (!robot->driving() || progress.waiting_for_release()) return false;
        const auto* timed = maps_.timed_detour(mission.map_id);
        return timed && timed->grant_window.state_renewal_time(
            std::span(base.edges).subspan(base.reached), progress.base_requested()).has_value();
    }
    return progress.waiting_for_release() || robot->driving() || stopped_on_node(*robot, graph, progress.last_node_id());
}

bool MissionRunner::stopped_for_passage(const Mission& mission, const Plan& plan, std::size_t step,
                                        const Graph& graph, const traffic::ProtectedRoute& base,
                                        const fms::v1::RobotStatus& robot) const {
    return base.reached == base.edges.size() && plan.progress[step].waiting_for_release() &&
        stopped_on_node(robot, graph, graph.nodes[base.nodes.back()].id) &&
        ready_to_cross(mission, plan, step, graph, base);
}

MissionRunner::OpposingLane MissionRunner::opposing_lane(
    const OpposingRequests& requests, std::string_view map, std::string_view from,
    std::string_view to, std::string_view robot) {
    const auto [begin, end] = requests.equal_range(OpposingKey{map, to, from});
    const GrantCandidate* peer = nullptr;
    for (auto it = begin; it != end; ++it) {
        const auto& entry = it->second;
        if (entry.mission->robot_id == robot) continue;
        if (peer && entry.mission->robot_id != peer->mission->robot_id) return {true, nullptr};
        // Если соседу нужно то же ребро на обоих шагах, учитываем текущий.
        if (!peer || (entry.mission->current_step &&
            entry.step == static_cast<std::size_t>(*entry.mission->current_step))) peer = &entry;
    }
    return {peer != nullptr, peer};
}

bool MissionRunner::at_opposing_entry(const OpposingRequests& requests, const Mission& mission,
                                      std::span<const std::string> path) {
    // Следующий узел уже общий, если встречным является въезд в него или выезд из него.
    for (std::size_t i = 0; i + 1 < path.size() && i < traffic::opposing_entry_edges; ++i)
        if (opposing_lane(requests, mission.map_id, path[i], path[i + 1], mission.robot_id).shared) return true;
    return false;
}

// Для основного маршрута и всех встречных используем одинаковую границу base.
traffic::ProtectedRoute MissionRunner::requested_path(
    const Graph& graph, const GrantCandidate& c, const traffic::ProtectedRoute& base) {
    auto path = base;
    for (auto i = base.nodes.size(); i < c.plan->routes[c.step].size(); ++i) {
        path.nodes.push_back(graph.node_index.at(c.plan->routes[c.step][i]));
        path.edges.push_back(graph.edge_index.at(c.plan->edges[c.step][i - 1]));
    }
    return path;
}

// У очереди и выбора пути один источник планов. Ссылки действуют только внутри visit.
bool MissionRunner::with_passage_routes(const Graph& graph, const OpposingRequests& opposing,
    const std::map<std::string_view, const GrantCandidate*>& candidates,
    const std::function<bool(std::span<const traffic::PassageRoute>)>& visit) const {
    const auto& map = graph.map_id;
    std::map<std::string, std::vector<std::uint32_t>> future;
    for (const auto& [lane, c] : opposing) {
        const auto& m = *c.mission;
        if (m.map_id != map || !m.current_step || c.step != static_cast<std::size_t>(*m.current_step) + 1 ||
            extensions_.contains(m.id) || future.contains(m.robot_id)) continue;
        // Только подтверждённая заявка следующего шага. Это не резерв.
        if (c.plan->traffic_version != graph.version || c.step >= c.plan->edges.size()) return false;
        const auto& edges = c.plan->edges[c.step];
        const auto n = std::min(edges.size(), traffic::GrantWindow::intersection_lookahead);
        auto& next = future[m.robot_id];
        for (std::size_t k = 0; k < n; ++k) {
            const auto edge = graph.edge_index.find(edges[k]);
            if (edge == graph.edge_index.end()) return false;
            next.push_back(edge->second);
        }
    }
    std::map<std::string, traffic::ProtectedRoute> plans;
    std::vector<traffic::PassageRoute> routes;
    for (const auto& [id, base] : traffic_routes_) {
        if (base.map != map) continue;
        const auto it = candidates.find(id);
        if (it == candidates.end() || extensions_.contains(it->second->mission->id)) {
            routes.push_back({base, base, future[id]});
            continue;
        }
        const auto& c = *it->second;
        const auto& state = c.plan->progress[c.step];
        if (c.plan->traffic_version != graph.version || c.plan->status_instance != mission_stream_instance_ ||
            base.nodes.size() != state.released_nodes() || base.reached != state.last_node_index())
            return false;
        auto& path = plans.emplace(id, requested_path(graph, c, base)).first->second;
        path.terminal_parking = next_moving_step(*c.plan, c.step) == c.plan->routes.size();
        routes.push_back({base, path});
    }
    return visit(routes);
}

bool MissionRunner::has_ready_opposing(const Graph& graph, const Mission& mission, const OpposingRequests& requests,
                                       std::span<const std::uint32_t> path, std::int64_t now,
                                       std::vector<traffic::ReadyPassage>* group) const {
    // Используем индекс выдачи и тот же горизонт проезда. Встречное ребро
    // должно быть одним из первых двух от уже достигнутой границы соседа.
    for (std::size_t i = 0; i + 1 < path.size() && i < traffic::GrantWindow::intersection_lookahead; ++i) {
        const auto& from = graph.nodes[path[i]].id;
        const auto& to = graph.nodes[path[i + 1]].id;
        const auto [begin, end] = requests.equal_range({graph.map_id, to, from});
        for (auto it = begin; it != end; ++it) {
            const auto& peer = it->second;
            const auto& other = *peer.mission;
            if (other.robot_id == mission.robot_id || other.current_step != static_cast<int>(peer.step) ||
                extensions_.contains(other.id) || peer.plan->traffic_version != graph.version) continue;

            const auto& base = traffic_routes_.at(other.robot_id);
            const auto tail = std::span(peer.plan->routes[peer.step]);
            const auto anchor = base.edges.size();
            if (base.map != graph.map_id || base.version != graph.version || base.nodes.empty() ||
                anchor >= tail.size() || tail[anchor] != graph.nodes[base.nodes.back()].id ||
                !traffic::reverse_at_entry(tail.subspan(anchor), from, to)) continue;

            const auto* robot = traffic_availability_->live_status(other.robot_id, mission_stream_instance_);
            if (!robot || robot->paused() || robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
                robot->safety().field_violation()) continue;
            const auto sample = google::protobuf::util::TimeUtil::TimestampToMilliseconds(robot->last_state_at());
            // Подтверждённая остановка действует в пределах штатного интервала state.
            if (sample <= now && now - sample <= traffic::DetourTiming::state_interval &&
                stopped_for_passage(other, *peer.plan, peer.step, graph, base, *robot)) {
                if (!group) return true;
                // Один встречный робот может входить в оба пути и занимать несколько рёбер.
                if (std::ranges::none_of(*group, [&](const auto& p) { return p.path.robot == base.robot; }))
                    group->push_back({requested_path(graph, peer, base), peer.rank,
                                      peer.plan->grant_wait.credit(other.priority)});
            }
        }
    }
    return group && !group->empty();
}

namespace {
// Для пробной выдачи берём резервы этого прохода, включая только что выданные.
// Совместную проверку выполняем и тогда, когда нет защищённых выездов.
bool check_trial_bases(const traffic::DepartureGeometry& scene, routing::Router& router,
    std::span<const traffic::ProtectedRoute> held, std::span<const traffic::ProtectedRoute> trials,
    const auto& protect_exits) {
    std::map<std::string, traffic::ProtectedRoute> routes;
    for (const auto& base : held)
        if (!routes.emplace(base.robot, base).second) return false;
    const auto clear = [&](std::span<const traffic::RequiredDeparture> exits) {
        return !traffic::joint_base_issue(scene.graph, router, scene.fleet, routes, trials, exits);
    };
    return clear({}) && protect_exits([&](auto&, auto, auto exits) { return clear(exits); });
}
} // namespace

std::optional<MissionRunner::GroupPassage> MissionRunner::opposing_group(
    const Graph& graph, const traffic::TimedDetourPlanner& planner, const GrantCandidate& candidate,
    const OpposingRequests& opposing, const traffic::TrafficPassages& passages,
    std::span<const traffic::TrafficOccupant> occupants,
    std::span<const traffic::ProtectedRoute> held, std::int64_t now,
    const traffic::IssuedDepartures& issued,
    const routing::Route* detour, std::size_t detour_clear) {
    struct Member {
        GrantCandidate candidate;
        std::size_t anchor;
        std::span<const std::string> path;
        std::vector<std::uint32_t> edges;
        std::vector<std::uint32_t> nodes;
    };
    std::vector<std::string> detour_path;
    if (detour) {
        if (detour->nodes.size() != detour->edges.size() + 1 || !detour_clear) return std::nullopt;
        const auto count = std::min(detour->nodes.size(), traffic::GrantWindow::intersection_lookahead + 2);
        for (auto node : std::span(detour->nodes).first(count))
            detour_path.push_back(graph.nodes.at(node).id);
    }
    std::vector<Member> group;
    group.reserve(traffic::max_passage_group);
    const auto add = [&](const GrantCandidate& entry) {
        const auto existing = std::ranges::find_if(group, [&](const Member& member) {
            return member.candidate.mission == entry.mission;
        });
        if (existing != group.end()) return existing->candidate.step == entry.step;
        if (group.size() == traffic::max_passage_group || !entry.mission->current_step) return false;

        const auto& base = traffic_routes_.at(entry.mission->robot_id);
        if (base.nodes.empty() || base.version != graph.version || base.map != graph.map_id ||
            entry.plan->traffic_version != graph.version || extensions_.contains(entry.mission->id)) return false;
        const bool future = entry.step != static_cast<std::size_t>(*entry.mission->current_step);
        const auto anchor = future ? 0 : base.edges.size();
        const bool changed = detour && entry.mission == candidate.mission;
        const auto& path = changed ? detour_path : entry.plan->routes[entry.step];
        const auto offset = changed ? 0 : anchor;
        if (offset + 1 >= path.size() || path[offset] != graph.nodes[base.nodes.back()].id) return false;
        group.push_back({entry, anchor, std::span(path).subspan(offset), {}, {}});
        return true;
    };
    if (!add(candidate)) return std::nullopt;

    // Обходим связанную группу по индексу встречных рёбер. Дальние хвосты
    // не участвуют, как и в действующем выборе порядка на перекрёстке.
    for (std::size_t i = 0; i < group.size(); ++i) {
        const auto path = group[i].path;
        for (std::size_t j = 0; j + 1 < path.size() && j < traffic::GrantWindow::intersection_lookahead; ++j) {
            const auto [begin, end] = opposing.equal_range({graph.map_id, path[j + 1], path[j]});
            for (auto it = begin; it != end; ++it) {
                if (it->second.mission == group[i].candidate.mission ||
                    (detour && it->second.mission == candidate.mission)) continue;
                if (!add(it->second)) return std::nullopt;
            }
        }
    }
    if (group.size() < 2) return std::nullopt;
    // У стоящей пары действует обычная очередь. Для подъезжающего
    // различаем текущий проезд и встречу на следующем шаге.
    const bool approaching_pair = group.size() == 2 && !detour &&
        std::ranges::any_of(group, [&](const Member& member) {
            const auto& c = member.candidate;
            const auto& base = traffic_routes_.at(c.mission->robot_id);
            const auto entry = graph.find_node(member.path[1]);
            return c.step != static_cast<std::size_t>(*c.mission->current_step) || !entry ||
                (!planner.grant_window.is_junction(*entry) && !at_opposing_entry(opposing, *c.mission, member.path)) ||
                base.reached != base.edges.size() ||
                !c.plan->progress[c.step].waiting_for_release() ||
                !ready_to_cross(*c.mission, *c.plan, c.step, graph, base);
        });
    std::ranges::sort(group, {}, [](const Member& member) { return member.candidate.mission->id; });

    auto* router = maps_.router(graph.map_id);
    if (!router) return std::nullopt;
    const auto& window = planner.grant_window;
    std::optional<traffic::OpposingApproachWindow> approach_window;
    if (approaching_pair) {
        const std::size_t waiting = group.front().candidate.mission == candidate.mission ? 0 : 1;
        const auto& own = traffic_routes_.at(candidate.mission->robot_id);
        if (own.reached != own.edges.size() || !candidate.plan->progress[candidate.step].waiting_for_release())
            return std::nullopt;
        const auto& other = group[1 - waiting].candidate;
        const auto& peer = traffic_routes_.at(other.mission->robot_id);
        const bool future = other.step != static_cast<std::size_t>(*other.mission->current_step);
        // Учитываем возраст State в оценке подхода. Прогноз SIPP не меняем.
        const auto age_limit = future ? traffic::DetourTiming::state_interval : traffic::DetourTiming::now;
        const auto motion = detour_observation(graph, peer, planner.forecast, now, age_limit).progress;
        if (!motion) return std::nullopt;
        approach_window = traffic::OpposingApproachWindow::observed(window, waiting,
            std::span(peer.edges).subspan(peer.reached), *motion, age_limit,
            future ? std::optional{peer.nodes.back()} : std::nullopt);
        if (!approach_window) return std::nullopt;
    }
    std::vector<std::uint32_t> parked;
    for (const auto& occupant : occupants) {
        if (occupant.map != graph.map_id || occupant.has_mission || !occupant.stationary) continue;
        if (const auto node = graph.find_node(occupant.node)) parked.push_back(*node);
    }
    for (const auto& base : held) {
        if (base.map == graph.map_id && base.terminal_parking && !base.nodes.empty())
            parked.push_back(base.nodes.back());
    }

    std::vector<traffic::PassageTiming> timings;
    timings.reserve(group.size());
    std::vector<traffic::StoppedPassage> stopped;
    stopped.reserve(group.size());
    constexpr auto state_interval = traffic::DetourTiming::state_interval;
    std::array<std::optional<traffic::Time>, traffic::max_passage_group> arrival{};
    for (auto& member : group) {
        const auto& entry = member.candidate;
        const auto count = std::min(member.path.size() - 1, traffic::GrantWindow::intersection_lookahead);
        if (detour && entry.mission == candidate.mission) {
            const auto checked = std::min(count, detour_clear);
            member.nodes.assign(detour->nodes.begin(), detour->nodes.begin() + checked + 1);
            member.edges.assign(detour->edges.begin(), detour->edges.begin() + checked);
            continue;
        }
        member.nodes.push_back(traffic_routes_.at(entry.mission->robot_id).nodes.back());
        for (const auto& id : std::span(entry.plan->edges[entry.step]).subspan(member.anchor, count)) {
            const auto edge = graph.edge_index.find(id);
            if (edge == graph.edge_index.end()) return std::nullopt;
            member.edges.push_back(edge->second);
            member.nodes.push_back(graph.edges[edge->second].to);
        }
        if (!std::ranges::equal(member.nodes, member.path.first(count + 1),
                [&](auto node, const auto& id) { return graph.nodes[node].id == id; })) return std::nullopt;
    }
    if (approach_window) approach_window->edges = group[approach_window->waiting].edges;

    const auto proposed = [&](const Member& member, std::size_t count) {
        auto base = traffic_routes_.at(member.candidate.mission->robot_id);
        base.edges.insert(base.edges.end(), member.edges.begin(), member.edges.begin() + count);
        base.nodes.insert(base.nodes.end(), member.nodes.begin() + 1, member.nodes.begin() + count + 1);
        return base;
    };
    for (auto& member : group) {
        const auto& entry = member.candidate;
        const auto& mission = *entry.mission;
        const auto& base = traffic_routes_.at(mission.robot_id);
        const auto current = static_cast<std::size_t>(*mission.current_step);
        const bool future = entry.step != current;

        // Текущее разрешение уже защищает подъезд. Прогноз времени нужен
        // только для порядка. Если ETA неизвестна, допускаем ранний подход.
        const auto* robot = traffic_availability_->live_status(mission.robot_id, mission_stream_instance_);
        if (!robot || robot->paused() || robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
            robot->safety().field_violation()) return std::nullopt;

        if (approach_window && approach_window->next_start) {
            const auto sample = google::protobuf::util::TimeUtil::TimestampToMilliseconds(robot->last_state_at());
            if (sample <= 0 || sample > now || now - sample > state_interval ||
                std::ranges::any_of(robot->errors(), [](const auto& error) {
                    return error.level() == fms::v1::ERROR_LEVEL_CRITICAL ||
                           error.level() == fms::v1::ERROR_LEVEL_FATAL;
                })) return std::nullopt;
        }

        traffic::GrantWindow::PassageEdges opposing_edges;
        if (detour && entry.mission != candidate.mission)
            opposing_edges = traffic::opposing_passage_edges(member.path, detour_path);
        const auto has_opposing_request = [&](std::size_t i) {
            const auto [begin, end] = opposing.equal_range({graph.map_id, member.path[i + 1], member.path[i]});
            return std::ranges::any_of(std::ranges::subrange(begin, end), [&](const auto& request) {
                return request.second.mission->robot_id != mission.robot_id &&
                    (!detour || request.second.mission != candidate.mission);
            });
        };
        for (std::size_t i = 0; i < opposing_edges.size() && i + 1 < member.path.size(); ++i) {
            if (!opposing_edges[i]) opposing_edges.set(i, has_opposing_request(i));
        }
        const bool at_stop = !future && stopped_for_passage(mission, *entry.plan, current, graph, base, *robot);
        std::size_t checked_exit = 0;
        constexpr auto horizon = traffic::GrantWindow::intersection_lookahead;
        if (!detour && !approach_window && at_stop && member.path.size() > horizon + 1 &&
            opposing_edges[horizon - 1]) {
            // Состав группы уже определён. За горизонтом проверяем продолжение
            // только до ближайшей остановки вне общей полосы.
            auto exit_route = proposed(member, horizon);
            checked_exit = traffic::opposing_exit_after_lookahead(member.path.size() - 1, opposing_edges,
                [&](std::size_t i) {
                    if (has_opposing_request(i) || std::ranges::any_of(group, [&](const Member& peer) {
                            return &peer != &member &&
                                std::ranges::find(peer.path, member.path[i + 1]) != peer.path.end();
                        })) return false;
                    const auto edge = graph.edge_index.find(entry.plan->edges[entry.step][member.anchor + i]);
                    if (edge == graph.edge_index.end()) return false;
                    const auto& segment = graph.edges[edge->second];
                    if (segment.from != exit_route.nodes.back() || graph.nodes[segment.to].id != member.path[i + 1] ||
                        window.is_junction(segment.to)) return false;
                    exit_route.edges.push_back(edge->second);
                    exit_route.nodes.push_back(segment.to);
                    return traffic_gate_.check(graph, occupants, held, exit_route).granted;
                },
                [&](std::size_t end) {
                    const bool finishes = end + 1 == member.path.size();
                    return (finishes || (!has_opposing_request(end) &&
                        passages.can_wait(graph.map_id, member.path[end], mission.robot_id))) &&
                        stop_admitted(mission, *entry.plan, entry.step, exit_route.nodes.back(), finishes, false);
                });
            if (checked_exit) {
                member.edges.assign(exit_route.edges.begin() + base.edges.size(), exit_route.edges.end());
                member.nodes.assign(exit_route.nodes.begin() + base.edges.size(), exit_route.nodes.end());
            }
        }
        stopped.push_back({member.nodes, entry.rank, opposing_edges, at_stop, checked_exit != 0});
        stopped.back().robot = mission.robot_id;
        // При замене хвоста порядком управляет ближайший проверенный выход.
        // Подъезжающий участвует в группе, но получает проезд с подтверждённого входа.
        if (detour || approach_window) continue;

        traffic::Time approach = 0;
        if (base.reached < base.edges.size()) {
            // Для очереди хватает обычного state с поправкой на его возраст.
            // Это время не попадает в прогноз освобождения ресурсов SIPP.
            const auto motion = detour_observation(graph, base, planner.forecast, now, state_interval).progress;
            const auto in_base = std::span(base.edges).subspan(base.reached);
            if (motion && motion->confirmed_edges == in_base.size()) {
                const auto eta = window.confirmed_approach_time(in_base, *motion, state_interval);
                arrival[stopped.size() - 1] = eta;
                approach = eta.value_or(traffic::kForever);
            } else if (robot->driving() && robot->localized() && robot->has_pose() &&
                       robot->pose().map_id() == graph.map_id &&
                       robot->last_node_id() == graph.nodes[base.nodes[base.reached]].id &&
                       std::hypot(robot->pose().x() - graph.nodes[base.nodes[base.reached]].x,
                                  robot->pose().y() - graph.nodes[base.nodes[base.reached]].y) <= kOnNodeTolerance &&
                       recovery_assessment::matches_move(*robot, mission.id, current, entry.plan->progress[current])) {
                const auto sample = google::protobuf::util::TimeUtil::TimestampToMilliseconds(robot->last_state_at());
                if (sample <= now && now - sample <= state_interval)
                    approach = std::max<traffic::Time>(0, window.remaining_time(in_base, {0, 1.0}) - (now - sample));
            }
        } else if (future || !at_tail_boundary(mission, *entry.plan, current, graph)) {
            if (!stopped_on_node(*robot, graph, member.path.front())) return std::nullopt;
            // Между шагами status миссии приходит раньше первого state
            // нового заказа. Заявка существует, выдача ждёт подтверждения.
            const auto& progress = entry.plan->progress[current];
            const bool new_step = current > 0 && base.edges.empty() && progress.revision() == 0;
            if (!new_step && !recovery_assessment::matches_move(*robot, mission.id, current, progress))
                return std::nullopt;
        }

        auto shared = member.nodes.size();
        std::vector<traffic::ParkingContinuation> departures;
        for (const auto& peer : group) {
            if (&peer == &member) continue;
            const auto common = std::ranges::find_first_of(member.nodes, peer.nodes);
            shared = std::min(shared, static_cast<std::size_t>(common - member.nodes.begin()));
            if (std::ranges::find(peer.nodes, member.nodes.back()) != peer.nodes.end())
                departures.push_back({peer.nodes.front(), peer.nodes.back()});
        }
        if (shared >= member.edges.size()) return std::nullopt;

        stopped.back().edges = member.edges;
        stopped.back().first_common = shared;
        stopped.back().ends_step = member.nodes.size() == member.path.size();

        const auto stop = member.nodes.back();
        // Для стоящей пары конечная точка на встречном ребре не освобождает полосу.
        // После прохода соседа здесь можно будет закончить обычной выдачей.
        const bool parks_in_lane = !checked_exit && group.size() == 2 && opposing_edges[member.edges.size() - 1];
        const bool can_go_first = checked_exit || (stopped.back().ends_step && !parks_in_lane &&
            traffic_gate_.check(graph, occupants, held, proposed(member, member.edges.size())).granted &&
            stop_admitted(mission, *entry.plan, entry.step, stop, true, false) &&
            !traffic::parking_blocks_exit(*router, stop, parked, departures) &&
            std::ranges::none_of(departures, [stop](const auto& route) { return route.goal == stop; }));

        const auto edges = std::span(member.edges);
        const auto to_entry = window.remaining_time(edges.first(shared), {0, 1.0});
        if (to_entry >= traffic::kForever - approach) return std::nullopt;
        timings.push_back({approach + to_entry, window.remaining_time(edges.subspan(shared), {0, 1.0}),
                           entry.rank, can_go_first});
        if (at_stop) {
            auto& credit = timings.back().credit.emplace(entry.plan->grant_wait.credit(mission.priority));
            // Сосед, которого уже пропустили, вернётся по встречному
            // ребру на следующем шаге. Его будущий путь не является base.
            if (credit.passed) credit.returning = std::ranges::any_of(group, [&](const Member& other) {
                const auto& c = other.candidate;
                return c.step != static_cast<std::size_t>(*c.mission->current_step) &&
                    traffic::returning_at_entry(entry.plan->grant_wait, c.mission->robot_id,
                                                member.nodes, other.nodes);
            });
        }
    }

    // Проверяем выход на том же снимке резервов, на котором считали очередь.
    std::array<bool, traffic::max_passage_group> occupied{};
    const auto can_stop = [&](std::size_t i, std::size_t end) {
        if (occupied[i]) return false;
        const auto& member = group[i];
        const auto& entry = member.candidate;
        const auto& mission = *entry.mission;
        const bool finishes = end + 1 == member.path.size();
        // Для обычной очереди весь путь до цели уже проверен на этом снимке.
        // У объезда и раннего проезда свои проверки ниже.
        if (finishes && !timings.empty()) return timings[i].can_go_first;
        const auto node = member.path[end];
        const bool replacing = detour && entry.mission == candidate.mission;
        // Остановка после раннего проезда или объезда оставляет путь встречному.
        if ((detour || approach_window) && std::ranges::any_of(group, [&](const Member& other) {
                return &other != &member && std::ranges::find(other.nodes, member.nodes[end]) != other.nodes.end();
            })) return false;
        if (!finishes && !passages.can_wait(graph.map_id, node, mission.robot_id) &&
            (replacing || !passages.can_wait_following(graph.map_id, node, mission.robot_id,
                {member.path[end - 1], member.path[end + 1]}))) return false;
        // Если префикс занят, более длинный путь по той же дороге тоже занят.
        occupied[i] = !traffic_gate_.check(graph, occupants, held, proposed(member, end)).granted;
        return !occupied[i] &&
            stop_admitted(mission, *entry.plan, entry.step, member.nodes[end], finishes, false);
    };
    const traffic::DepartureGeometry scene{graph, occupants};
    // Учитываем соседа только при сравнении очередей. Резервы остаются в силе.
    const auto estimate = [&](std::size_t i) -> std::optional<traffic::Time> {
        if (!stopped[i].ready) return arrival[i];
        const auto first = traffic_gate_.check(graph, occupants, held, proposed(group[i], 1));
        if (first.granted) return 0;
        const auto owner = std::ranges::find(held, first.blocking_robot, &traffic::ProtectedRoute::robot);
        if (owner == held.end() || owner->reached >= owner->edges.size() ||
            owner->nodes.size() != owner->edges.size() + 1) return {};
        const auto motion = detour_observation(graph, *owner, planner.forecast, now, state_interval).progress;
        if (!motion) return {};
        return traffic::approach_after_clearance(window, scene, stopped[i], owner->robot,
            std::span(owner->nodes).subspan(owner->reached), std::span(owner->edges).subspan(owner->reached),
            *motion, state_interval);
    };
    std::vector<std::size_t> selected;
    auto passage = traffic::plan_opposing_passage(window, timings, stopped, can_stop,
        approach_window, scene, estimate, &selected);
    if (!passage) return std::nullopt;
    // Сначала проверяем текущие резервы. Сохранённый порядок применяем
    // только к обычной выдаче на том же шаге.
    const traffic::DepartureOrder* previous = nullptr;
    if (!timings.empty() && !issued.orders.empty() &&
        std::ranges::none_of(group, [](const Member& m) {
            return m.candidate.step_attempt > 1 || m.candidate.mission->transit_yield;
        })) {
        previous = issued.retain(window, scene, stopped, *passage, selected,
            [&](std::size_t i, std::string_view leader) {
                const auto first = traffic_gate_.check(graph, occupants, held, proposed(group[i], 1));
                return !first.granted && first.blocking_robot == leader;
            });
    }
    pass_trace_.group(candidate.mission->id, stopped, *passage, selected, previous != nullptr);
    const auto& winner = group[passage->member];
    const auto granted = passage->edges;
    const auto& self = *std::ranges::find_if(group, [&](const Member& member) {
        return member.candidate.mission == candidate.mission;
    });
    // Сравниваем только до первого резерва. Возвращаем действующее решение.
    if (&self == &winner && !previous && !detour && !approach_window &&
        (!selected.empty() || group.size() == 2)) {
        pass_trace_.compare(candidate.mission->id, [&] {
            const auto can_hold = [&](std::size_t i, std::size_t end) {
                const auto& m = group[i];
                const auto& c = m.candidate;
                return passages.can_wait(graph.map_id, m.path[end], c.mission->robot_id) &&
                    stop_admitted(*c.mission, *c.plan, c.step, m.nodes[end], false, false);
            };
            const auto together = [&](std::span<const std::size_t> lengths) {
                std::vector<traffic::ProtectedRoute> trials;
                for (std::size_t i = 0; i < lengths.size(); ++i)
                    if (lengths[i]) trials.push_back(proposed(group[i], lengths[i]));
                return check_trial_bases(scene, *router, held, trials,
                    [&](const auto& check) { return with_joint_exits(graph, {}, check); });
            };
            return traffic::compare_departures(window, scene, timings, stopped, *passage,
                selected, {can_hold, together});
        });
    }
    if (&self == &winner) {
        GroupPassage result{true, granted, winner.candidate.mission->robot_id, passage->shared};
        if (previous) {
            result.retained_order = true;
            result.order = previous->following();
            return result;
        }
        if (!detour && selected.size() >= 3 && selected.front() == passage->member) {
            auto& order = result.order.emplace();
            order.map = graph.map_id;
            order.version = graph.version;
            order.epoch = mission_stream_epoch_;
            order.checked_exits = selected.size() == group.size() &&
                std::ranges::all_of(selected, [&](auto i) { return passage->checked_edges[i] != 0; });
            // У будущего шага свой ключ, хотя робот ещё завершает предыдущий.
            for (auto index : selected) {
                const auto& member = group[index];
                const auto& c = member.candidate;
                const auto& m = *c.mission;
                if (c.step_attempt > 1 || m.transit_yield) {
                    result.order.reset();
                    break;
                }
                // Запоминаем путь до проверенного выезда. Изменение дальнего
                // хвоста за ним не меняет очередь на этой полосе.
                const auto limit = passage->checked_edges[index];
                const auto edges = limit ? stopped[index].edges.first(limit) : stopped[index].edges;
                order.sequence.push_back({m.robot_id,
                    std::format("{}/{}/s{}", m.id, journal_attempt(m.id), c.step),
                    member.anchor, {edges.begin(), edges.end()}});
            }
        }
        // Группа уже выбрала направление и проверила выезд дальнего.
        // Попутный сосед может выехать, пока победитель подъезжает.
        if (detour && !candidate.mission->transit_yield) {
            if (const auto peers = traffic::merge_peers(stopped, *passage)) {
                const auto i = peers->lead;
                const auto& lead = group[i];
                const auto& c = lead.candidate;
                const auto& other = group[peers->opposing];
                const auto& opp = *other.candidate.mission;
                if (c.mission->transit_yield || c.mission->priority != candidate.mission->priority ||
                    opp.current_step != static_cast<int>(other.candidate.step)) return result;
                const auto end = window.shared_exit(lead.nodes, lead.edges.size(), stopped[i].shared,
                    [&](auto at) { return can_stop(i, at); });
                if (!end) return result;
                auto approach = traffic::merge_approach(graph, window, passages, occupants,
                    traffic_routes_.at(candidate.mission->robot_id), c.mission->robot_id,
                    {std::span(self.nodes).first(granted + 1), std::span(self.edges).first(granted), 0},
                    {std::span(lead.nodes).first(end + 1), std::span(lead.edges).first(end), 0},
                    traffic_routes_.at(opp.robot_id), opp.id, other.path);
                if (approach && stop_admitted(*candidate.mission, *candidate.plan, candidate.step,
                                              self.nodes[approach->edges], false, false))
                    result.merge = GroupPassage::MergeGrant{{c, proposed(lead, end), stopped[i].shared},
                                                            std::move(*approach)};
            }
        }
        // Сначала проверяем обе очереди. До длинной выдачи проверяем
        // независимый выезд единственного встречного на этом участке.
        if (!detour || result.merge || candidate.mission->transit_yield) return result;
        const auto opponent = traffic::joint_opponent(stopped, *passage);
        if (!opponent) return result;
        const auto& c = group[*opponent].candidate;
        const auto& m = *c.mission;
        const auto& far = traffic_routes_.at(candidate.mission->robot_id);
        const auto& near = traffic_routes_.at(m.robot_id);
        if (!near.edges.empty() || m.current_step != static_cast<int>(c.step) || m.transit_yield ||
            m.priority != candidate.mission->priority || c.rank.score != candidate.rank.score ||
            c.step_attempt != 1 || !can_replan_actions(m.steps.at(c.step).actions)) return result;

        const bool ready = at_tail_boundary(m, *c.plan, c.step, graph);
        if (!ready) {
            // Ещё видим предыдущий заказ. Сам робот уже на старте следующего шага.
            const auto* state = traffic_availability_->live_status(m.robot_id, mission_stream_instance_);
            const auto& move = c.plan->progress.at(c.step);
            if (!c.step || !state || move.revision() || move.released_nodes() != 1 ||
                !stopped_on_node(*state, graph, graph.nodes[near.nodes.back()].id) ||
                state->observed_order().order_id() != std::format("{}-s{}", m.id, c.step - 1)) return result;
        }
        auto pair = traffic::joint_passage(graph, *router, window, occupants, held, passages,
            far, *detour, granted, near, c.plan->edges[c.step]);
        if (pair && stop_admitted(m, *c.plan, c.step, pair->side.nodes[pair->exit_edges], false, false) &&
            stop_admitted(*candidate.mission, *candidate.plan, candidate.step,
                          detour->nodes[pair->approach], false, false))
            result.joint = GroupPassage::JointGrant{c, std::move(*pair), ready};
        return result;
    }

    // Уступающий может подъехать до точки перед первым общим узлом.
    // Действующие проверки дальше выберут, можно ли на этой точке ждать.
    const auto limit = traffic::passage::approach_limit(self.nodes, std::span(winner.nodes).first(granted + 1));
    if (!limit) return std::nullopt;
    GroupPassage result{false, *limit, winner.candidate.mission->robot_id};
    result.retained_order = previous != nullptr;
    if (detour)
        result.peer = GroupPassage::PeerGrant{winner.candidate, proposed(winner, granted), passage->shared};
    return result;
}

std::optional<MissionRunner::GroupPassage> MissionRunner::early_passage(
    const Graph& graph, const traffic::TimedDetourPlanner& planner, const GrantCandidate& candidate,
    const traffic::IntersectionApproach& route, std::size_t clear, const traffic::TrafficPassages& passages,
    std::span<const traffic::TrafficOccupant> occupants, std::span<const traffic::ProtectedRoute> held,
    const OpposingRequests& opposing, const std::function<bool(std::size_t)>& safe_stop, std::int64_t now) {
    const auto& mission = *candidate.mission;
    const auto& window = planner.grant_window;
    const auto limit = std::min(clear, traffic::GrantWindow::intersection_lookahead);
    traffic::GrantWindow::PassageEdges shared;
    const auto owners = [&](std::size_t i) {
        return passages.other_owners(graph.map_id, graph.nodes[route.nodes[i]].id, mission.robot_id);
    };
    const auto against = [&](std::size_t i) {
        return opposing_lane(opposing, graph.map_id, graph.nodes[route.nodes[i]].id,
                             graph.nodes[route.nodes[i + 1]].id, mission.robot_id);
    };
    for (std::size_t i = 0; i < limit; ++i) {
        const auto next = owners(i + 1);
        shared.set(i, !next || !next->front().empty() || !next->back().empty() || against(i).shared);
    }

    const auto exit = window.shared_exit(route.nodes, limit, shared, [&](std::size_t end) {
        const auto there = owners(end);
        return there && there->front().empty() && there->back().empty() && safe_stop(end);
    });
    if (!exit || (exit < route.edges.size() && against(exit).shared)) return std::nullopt;

    // Собираем владельцев только у выбранного проезда. Встречная заявка
    // будущего шага может быть в индексе до появления в текущем маршруте.
    std::set<std::string_view> robots;
    const GrantCandidate* opposite = nullptr;
    for (std::size_t i = 0; i < exit; ++i) {
        const auto next = owners(i + 1);
        if (!next) return std::nullopt;
        for (auto robot : *next) if (!robot.empty()) robots.insert(robot);
        const auto lane = against(i);
        if (!lane.shared) continue;
        if (!lane.peer) return std::nullopt;
        if (i < traffic::opposing_entry_edges) opposite = lane.peer;
        robots.insert(lane.peer->mission->robot_id);
    }
    if (robots.empty() || robots.size() >= traffic::max_passage_group) return std::nullopt;

    for (auto i = exit; i < shared.size(); ++i) shared.reset(i);
    GroupPassage result{true, exit, mission.robot_id, shared};
    traffic::DetourObservation single;
    std::vector<traffic::GrantWindow::PeerApproach> peers;
    for (auto robot : robots) {
        const auto entry = traffic_routes_.find(std::string(robot));
        if (entry == traffic_routes_.end()) return std::nullopt;
        const auto& base = entry->second;
        const auto* status = traffic_availability_->live_status(base.robot, mission_stream_instance_);
        if (!status || status->paused() || status->safety().field_violation() ||
            status->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
            base.reached >= base.edges.size()) return std::nullopt;
        constexpr auto age_limit = traffic::DetourTiming::state_interval;
        const auto state = detour_observation(graph, base, planner.forecast, now, age_limit);
        if (robots.size() == 1) single = state;
        if (!state.progress) break;
        const auto remaining = std::span(base.edges).subspan(base.reached);
        const auto arrival = window.confirmed_approach_time(remaining, *state.progress, age_limit);
        if (!arrival || *arrival == 0) break;
        // Убираем запас от округления длительностей вверх. Соседа считаем
        // способным выбрать самый быстрый путь сразу после конца base.
        peers.push_back({base.nodes.back(), std::max<traffic::Time>(0,
            *arrival - static_cast<traffic::Time>(remaining.size() + 1))});
    }
    const traffic::IntersectionApproach through{route.nodes.first(exit + 1), route.edges.first(exit), 0};
    if (peers.size() == robots.size() && window.clears_before_peers(through.nodes, through.edges, peers))
        return result;

    // Если времени для проезда по прогнозу нет, проверяем независимый подход.
    // Сложную группу, будущий шаг и старший приоритет оставляем обычной очереди.
    if (robots.size() != 1 || !opposite || opposite->rank.score > candidate.rank.score ||
        opposite->mission->current_step != static_cast<int>(opposite->step) ||
        extensions_.contains(opposite->mission->id) || opposite->step >= opposite->plan->edges.size()) return {};
    const auto& base = traffic_routes_.at(opposite->mission->robot_id);
    const auto& edges = opposite->plan->edges[opposite->step];
    if (edges.size() <= base.edges.size()) return {};
    result.peer_stop = traffic::opposing_wait_point(graph, window, passages, occupants, held,
        mission.robot_id, through, base.robot, std::span(edges).subspan(base.edges.size()), single);
    if (!result.peer_stop ||
        !stop_admitted(*opposite->mission, *opposite->plan, opposite->step, *result.peer_stop, false, false)) return {};
    return result;
}

bool MissionRunner::clears_before_next_step(const Graph& graph, const traffic::TimedDetourPlanner& planner,
                                            const GrantCandidate& peer, std::span<const std::uint32_t> edges,
                                            std::int64_t now) const {
    const auto& mission = *peer.mission;
    if (!mission.current_step || peer.step != static_cast<std::size_t>(*mission.current_step) + 1 ||
        extensions_.contains(mission.id)) return false;
    const auto& base = traffic_routes_.at(mission.robot_id);
    const auto motion = detour_observation(graph, base, planner.forecast, now).progress;
    if (!motion) return false;

    // Считаем до начала следующего шага, даже если его общий участок дальше.
    // За время между кадром и расчётом сосед мог уже успеть подъехать ближе.
    const auto approach = planner.grant_window.confirmed_approach_time(
        std::span(base.edges).subspan(base.reached), *motion, traffic::DetourTiming::now);
    return approach && planner.grant_window.clears_before_arrival(edges, *approach);
}

std::optional<std::vector<traffic::IntersectionDependency>> MissionRunner::intersection_dependencies(
    const Graph& graph, const traffic::GrantWindow& window,
    const GrantCandidate& first, const GrantCandidate& peer,
    const IntersectionProposal& proposal, const WaitingGoals& waiting_goals,
    std::span<const traffic::TrafficOccupant> occupants, std::span<const traffic::ProtectedRoute> held) {
    const auto& route = proposal.route;
    // У многолюдного узла сохраняем штатную очередь. Число проверок
    // выхода ограничено даже при большом числе ожидающих роботов.
    constexpr std::size_t max_waiters = 4;
    std::vector<std::pair<std::size_t, const GrantCandidate*>> candidates;
    for (auto index = proposal.wait_at; index < route.nodes.size(); ++index) {
        const auto node = route.nodes[index];
        const auto later = route.nodes.subspan(index + 1);
        if (std::ranges::find(later, node) != later.end()) continue;
        const auto [begin, end] = waiting_goals.equal_range({graph.map_id, graph.nodes[node].id});
        for (auto it = begin; it != end; ++it) {
            const auto& entry = *it->second;
            if (entry.mission == first.mission || entry.mission == peer.mission ||
                extensions_.contains(entry.mission->id)) continue;
            const auto& progress = entry.plan->progress[entry.step];
            const auto* robot = traffic_availability_->live_status(entry.mission->robot_id, mission_stream_instance_);
            if (!robot || robot->paused() || robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
                robot->safety().field_violation() || !stopped_on_node(*robot, graph, progress.last_node_id()) ||
                !recovery_assessment::matches_move(*robot, entry.mission->id, entry.step, progress)) continue;
            if (candidates.size() == max_waiters) return std::nullopt;
            candidates.emplace_back(index, &entry);
        }
    }

    std::vector<traffic::IntersectionDependency> dependents;
    if (candidates.empty()) return dependents;
    auto* router = maps_.router(graph.map_id);
    const auto goal = graph.find_node(first.plan->routes[first.step].back());
    if (!router || !goal) return std::nullopt;
    const traffic::ParkingContinuation departure{route.nodes[proposal.wait_at], *goal};
    std::vector<std::uint32_t> parked;
    for (const auto& occupant : occupants) {
        if (occupant.map != graph.map_id || !occupant.stationary || occupant.has_mission) continue;
        if (const auto node = graph.find_node(occupant.node)) parked.push_back(*node);
    }
    for (const auto& base : held) {
        if (base.map == graph.map_id && base.version == graph.version && base.terminal_parking && !base.nodes.empty())
            parked.push_back(base.nodes.back());
    }

    for (const auto& [index, entry] : candidates) {
        const auto stop = route.nodes[index];
        // Совпадения узлов мало. Проверяем, закрывает ли остановка третьего
        // робота последний путь из выбранной точки ожидания A.
        if (!traffic::parking_blocks_exit(*router, stop, parked, std::span(&departure, 1))) continue;

        auto wanted = traffic_routes_.at(entry->mission->robot_id);
        const auto& progress = entry->plan->progress[entry->step];
        if (wanted.reached + 1 != wanted.nodes.size() || wanted.nodes.size() != progress.released_nodes())
            continue;
        const auto issued = wanted.edges.size();
        for (const auto& id : std::span(entry->plan->edges[entry->step]).subspan(issued)) {
            const auto edge = graph.edge_index.find(id);
            if (edge == graph.edge_index.end()) return std::nullopt;
            wanted.edges.push_back(edge->second);
            wanted.nodes.push_back(graph.edges[edge->second].to);
        }
        // Оцениваем задержку робота, которому доступен этот путь по фактическим резервам.
        if (!traffic_gate_.check(graph, occupants, held, wanted).granted) continue;

        auto last_shared = index;
        const auto upcoming = std::span(wanted.nodes).subspan(issued + 1);
        for (auto at = index + 1; at < route.nodes.size(); ++at) {
            if (std::ranges::find(upcoming, route.nodes[at]) != upcoming.end()) last_shared = at;
        }
        // При выдаче, заканчивающейся на общем узле, время его освобождения неизвестно.
        if (last_shared == route.edges.size()) return std::nullopt;
        const auto arrival = window.remaining_time(std::span(wanted.edges).subspan(issued), {0, 1.0});
        const auto drive = window.remaining_time(route.edges.first(last_shared + 1), {0, 1.0});
        if (drive >= traffic::kForever - route.to_boundary) return std::nullopt;
        dependents.push_back({arrival, route.to_boundary + drive});
    }
    return dependents;
}

std::optional<traffic::Time> MissionRunner::stopped_approach_time(
    const Graph& graph, const GrantCandidate& peer, const traffic::ProtectedRoute& base,
    std::size_t current_step, std::int64_t now) const {
    const auto& mission = *peer.mission;
    const auto& plan = *peer.plan;
    const bool next_step = peer.step == current_step + 1;
    const auto* robot = traffic_availability_->live_status(mission.robot_id, mission_stream_instance_);
    if (!robot || robot->mission_id() != mission.id || robot->paused() || robot->driving() ||
        robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
        robot->safety().field_violation()) return std::nullopt;
    const auto sample = google::protobuf::util::TimeUtil::TimestampToMilliseconds(robot->last_state_at());
    if (sample > now || now - sample > traffic::DetourTiming::limits.max_sample_age) return std::nullopt;

    const auto& anchor = graph.nodes[base.nodes.back()];
    if (stopped_on_node(*robot, graph, anchor.id)) return traffic::Time{0};

    // В конце последнего ребра driving может сброситься до смены lastNodeId.
    // Свежую позу у границы учитываем только для выбора очередности следующего шага.
    if (!next_step || base.reached + 1 != base.edges.size() || !robot->localized() || !robot->has_pose() ||
        robot->pose().map_id() != graph.map_id ||
        !recovery_assessment::matches_move(*robot, mission.id, current_step, plan.progress[current_step]))
        return std::nullopt;
    if (!(std::hypot(robot->pose().x() - anchor.x, robot->pose().y() - anchor.y) <= kOnNodeTolerance))
        return std::nullopt;
    return traffic::DetourTiming::limits.release_margin;
}

// Остановка у конца шага позволяет определить порядок до первого State нового заказа.
std::optional<MissionRunner::Arrival> MissionRunner::intersection_arrival(
    const Crossing& scan, const GrantCandidate& peer, bool following_merge, std::int64_t now) const {
    const auto& graph = scan.request.graph;
    const auto& planner = scan.request.planner;
    const auto& mission = *peer.mission;
    const auto& plan = *peer.plan;
    const auto& base = traffic_routes_.at(mission.robot_id);
    if (extensions_.contains(mission.id) || plan.status_instance != mission_stream_instance_ ||
        plan.traffic_version != graph.version || base.map != graph.map_id || base.version != graph.version ||
        base.nodes.empty() || !mission.current_step) return std::nullopt;

    const auto current_step = static_cast<std::size_t>(*mission.current_step);
    const bool next_step = peer.step == current_step + 1;
    if (following_merge) {
        const auto* robot = traffic_availability_->live_status(mission.robot_id, mission_stream_instance_);
        if (peer.step != current_step || !robot || !stopped_for_passage(mission, plan, current_step, graph, base, *robot))
            return std::nullopt;
    }
    bool defer = next_step;
    traffic::Time to_boundary = 0;
    if (base.reached < base.edges.size()) {
        const auto motion = detour_observation(graph, base, planner.forecast, now).progress;
        if (motion && motion->confirmed_edges == base.edges.size() - base.reached) {
            to_boundary = planner.grant_window.remaining_time(std::span(base.edges).subspan(base.reached), *motion);
            if (to_boundary > 15'000) return std::nullopt;
        } else {
            if (!next_step) return std::nullopt;
            const auto approach_time = stopped_approach_time(graph, peer, base, current_step, now);
            if (!approach_time) return std::nullopt;
            to_boundary = *approach_time;
        }
    } else if (!at_tail_boundary(mission, plan, peer.step, graph)) {
        // Между шагами dispatch может ещё ждать первый state нового заказа.
        if (!next_step && (peer.step == 0 || base.nodes.size() != 1 ||
            plan.progress[peer.step].revision() != 0)) return std::nullopt;
        if (!stopped_approach_time(graph, peer, base, current_step, now)) return std::nullopt;
        defer = true;
    }

    return Arrival{next_step ? std::size_t{1} : base.nodes.size(), to_boundary, defer};
}

std::optional<traffic::ProtectedRoute> MissionRunner::intersection_exit(
    const Crossing& scan, const GrantCandidate& peer, const IntersectionProposal& proposal,
    const traffic::IntersectionApproach& route, std::size_t issued, std::size_t stop) {
    const auto& first = scan.request.candidate;
    const auto& graph = scan.request.graph;
    const auto& check = scan.request.pass.check;
    const auto& passages = scan.request.pass.passages.value();
    const auto& opposing = check.opposing;
    const auto& window = scan.approach.window;
    const auto& occupants = check.snapshot.occupants();
    const auto& held = check.reservations.held();
    const auto& mission = *peer.mission;
    auto& plan = *peer.plan;
    const auto& path = plan.routes[peer.step];
    const auto& route_edges = plan.edges[peer.step];
    const auto& base = traffic_routes_.at(mission.robot_id);
    const auto& [nodes, edges, time] = route;
    const auto can_wait = [&](std::uint32_t node) {
        // Учитываем выбранный объезд до постановки команд. Исключаем старый
        // хвост уступающего только в точке, которую объезд обходит.
        std::string_view replaced_tail_of;
        if (!proposal.detour.empty()) {
            if (std::ranges::find(proposal.detour, node) != proposal.detour.end()) return false;
            replaced_tail_of = first.mission->robot_id;
        }
        return passages.can_wait(graph.map_id, graph.nodes[node].id, mission.robot_id, replaced_tail_of);
    };

    const auto node = nodes[stop];
    const auto boundary = issued + stop - 1;
    const bool finishes_step = boundary + 1 == path.size();
    // Конец выдачи за одним участком может оказаться внутри другого.
    if (opposing_lane(opposing, graph.map_id, path[boundary - 1], path[boundary], mission.robot_id).shared ||
        (!finishes_step &&
         opposing_lane(opposing, graph.map_id, path[boundary], path[boundary + 1], mission.robot_id).shared))
        return {};
    const bool compatible_stop = proposal.following_merge && !finishes_step &&
        passages.can_wait_following(graph.map_id, path[boundary], mission.robot_id,
                                    {path[boundary - 1], path[boundary + 1]});
    if (!finishes_step && !compatible_stop && (window.inside_corridor(node) || !can_wait(node)))
        return {};
    if (!stop_admitted(mission, plan, peer.step, node, finishes_step, false)) return {};

    // Прогноз задаёт порядок. В проверку входят все реальные резервы,
    // включая участок от текущей границы до выхода за общий проезд.
    auto wanted = base;
    wanted.nodes.insert(wanted.nodes.end(), nodes.begin() + 1, nodes.begin() + stop + 1);
    wanted.edges.insert(wanted.edges.end(), edges.begin(), edges.begin() + stop);
    if (proposal.following_merge && !finishes_step) {
        // Ставим в base только проезд до остановки, но проверяем и ребро
        // выхода. Сосед не должен занять следующий узел до слияния.
        const auto next_edge = graph.edge_index.find(route_edges[boundary]);
        if (next_edge == graph.edge_index.end()) return {};
        auto exit = wanted;
        exit.edges.push_back(next_edge->second);
        exit.nodes.push_back(graph.edges[next_edge->second].to);
        if (!traffic_gate_.check(graph, occupants, held, exit).granted) return {};
    } else if (!traffic_gate_.check(graph, occupants, held, wanted).granted) return {};
    return wanted;
}

// Возвращаем проверенное предложение. Только исполнитель может изменить base.
std::optional<MissionRunner::IntersectionDecision> MissionRunner::propose_intersection_first(
    const Crossing& scan, const GrantCandidate& peer, const IntersectionProposal& proposal, std::int64_t now) {
    const auto started = traffic::GrantClock::now();
    const auto arrival = intersection_arrival(scan, peer, proposal.following_merge, now);
    if (!arrival) return {};
    const auto& first = scan.request.candidate;
    const auto& graph = scan.request.graph;
    const auto& check = scan.request.pass.check;
    const auto& mission = *peer.mission;
    const auto& plan = *peer.plan;
    const auto& base = traffic_routes_.at(mission.robot_id);
    const auto& path = plan.routes.at(peer.step);
    const auto total = path.size();
    const auto issued = arrival->issued;
    if (issued >= total || path[issued - 1] != graph.nodes[base.nodes.back()].id)
        return std::nullopt;
    const auto lookahead = std::min(total - issued, traffic::GrantWindow::intersection_lookahead);
    const auto& route_edges = plan.edges.at(peer.step);
    std::vector<std::uint32_t> nodes{base.nodes.back()};
    std::vector<std::uint32_t> edges;
    for (std::size_t i = 0; i < lookahead; ++i) {
        const auto edge = graph.edge_index.find(route_edges.at(issued + i - 1));
        if (edge == graph.edge_index.end()) return std::nullopt;
        edges.push_back(edge->second);
        nodes.push_back(graph.edges[edge->second].to);
    }

    const traffic::IntersectionApproach route{nodes, edges, arrival->to_boundary};
    std::optional<traffic::ProtectedRoute> granted;
    const auto can_clear = [&](std::size_t stop) {
        auto exit = intersection_exit(scan, peer, proposal, route, issued, stop);
        if (!exit) return false;
        granted = std::move(exit);
        return true;
    };
    const auto& window = scan.approach.window;
    const auto order = window.intersection_order(proposal.route, route, can_clear, proposal.following_merge);
    // Ставим проезд в очередь только для того узла, где сравнили заявки.
    if (!order || !granted || order->junction_index != proposal.junction ||
        (arrival->defer && order->last_shared_index == order->junction_index)) return std::nullopt;

    if (first.rank.score == peer.rank.score) {
        const auto dependents = intersection_dependencies(
            graph, window, first, peer, proposal, scan.requests.waiting_goals,
            check.snapshot.occupants(), check.reservations.held());
        if (!dependents) return std::nullopt;
        const auto waits = window.intersection_wait(proposal.route, *order, proposal.wait_at, arrival->to_boundary, *dependents);
        if (waits.keep_order <= waits.give_way) {
            if (!dependents->empty()) {
                spdlog::info("[traffic] crossing wait {}: {} before {} ({} ms first, {} ms giving way, {} dependent)",
                    graph.nodes[proposal.route.nodes[proposal.junction]].id,
                    first.mission->robot_id, mission.robot_id, waits.keep_order, waits.give_way, dependents->size());
            }
            return std::nullopt;
        }
    }

    // До подтверждения шага сохраняем только порядок. Когда он начнётся,
    // обычный проход повторно проверит выезд и текущие резервы.
    if (arrival->defer) return IntersectionDecision{*order, std::nullopt, started};
    return IntersectionDecision{*order, std::move(granted), started};
}
