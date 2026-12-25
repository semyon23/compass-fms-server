#include "missions/WorkPoint.hpp"

#include "fms_types.pb.h"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/TransitYield.hpp"

#include <algorithm>
#include <format>
#include <iterator>
#include <unordered_map>
#include <unordered_set>

namespace work_point {
namespace {

std::string_view field(const nlohmann::json& object, std::string_view key) {
    const auto value = object.find(key);
    return value != object.end() && value->is_string() ? value->get_ref<const std::string&>() : std::string_view{};
}

std::string_view load_id(const nlohmann::json& action) {
    const auto params = action.find("actionParameters");
    if (params == action.end() || !params->is_array()) return {};
    for (const auto& param : *params)
        if (field(param, "key") == "loadId") return field(param, "value");
    return {};
}

// Только для двух частей одного ещё не выданного шага без действий.
// Пропускаем заезд в карман по общему узлу. Сохраняем направленные рёбра.
std::optional<routing::Route> without_pocket(const routing::Router& router,
    const routing::Route& out, const routing::Route& onward) {
    if (out.edges.size() < 2 || onward.edges.empty()) return {};
    std::unordered_map<std::uint32_t, std::size_t> back;
    for (std::size_t j = 1; j < onward.nodes.size(); ++j) back.emplace(onward.nodes[j], j);
    for (std::size_t i = 1; i < out.edges.size(); ++i) {
        const auto join = back.find(out.nodes[i]);
        if (join == back.end()) continue;
        const auto j = join->second;
        routing::Route path;
        path.nodes.assign(out.nodes.begin(), out.nodes.begin() + i + 1);
        path.edges.assign(out.edges.begin(), out.edges.begin() + i);
        path.nodes.insert(path.nodes.end(), onward.nodes.begin() + j + 1, onward.nodes.end());
        path.edges.insert(path.edges.end(), onward.edges.begin() + j, onward.edges.end());
        path.seconds = router.path_seconds(path.edges);
        if (path.seconds < out.seconds + onward.seconds) return path;
        return {};
    }
    return {};
}

} // namespace

void ApproachArrival::observe(traffic::GrantWait::Position position, std::uint64_t epoch, std::int64_t state_ms) {
    if (!at(position, epoch)) observed_ = Observation{position, epoch, state_ms};
}

std::optional<std::int64_t> ApproachArrival::at(traffic::GrantWait::Position position, std::uint64_t epoch) const {
    if (!observed_ || observed_->position != position || observed_->epoch != epoch) return std::nullopt;
    return observed_->state_ms;
}

bool move_only(const Mission& mission) {
    return mission.yield_from.empty() && !mission.steps.empty() &&
        std::ranges::all_of(mission.steps, [](const auto& step) { return step.actions.empty(); });
}

bool simple_move(const Mission& mission) {
    return mission.steps.size() == 1 && move_only(mission);
}

bool same_move_queue(const Mission& first, std::size_t step, const Mission& other) {
    if (first.id == other.id || first.map_id != other.map_id || step >= first.steps.size() ||
        !move_only(first) || !move_only(other)) return false;
    const auto peer_step = current_stop(other);
    return peer_step && first.steps[step].node_id == other.steps[*peer_step].node_id;
}

bool before(const Mission& left, const Mission& right, QueuePosition left_position, QueuePosition right_position) {
    if (left_position.issued != right_position.issued) return left_position.issued;
    if (left_position.arrived_at.has_value() != right_position.arrived_at.has_value())
        return left_position.arrived_at.has_value();
    if (left_position.arrived_at != right_position.arrived_at)
        return left_position.arrived_at < right_position.arrived_at;
    // До подтверждённого подъезда и при одинаковом времени действует прежний порядок.
    if (left.priority != right.priority) return left.priority > right.priority;
    if (left.created_at_ms != right.created_at_ms) return left.created_at_ms < right.created_at_ms;
    return left.id < right.id;
}

std::optional<std::size_t> current_stop(const Mission& mission) {
    if (!mission.yield_from.empty() || mission.finished() || mission.state == "CANCELING") return {};
    const auto index = static_cast<std::size_t>(mission.current_step.value_or(0));
    if (index >= mission.steps.size()) return {};
    if (index + 1 == mission.steps.size() || !mission.steps[index].actions.empty() || move_only(mission)) return index;
    return {};
}

QueueChoice first_move(const Mission& mission, std::size_t step, std::span<Mission* const> active,
                       const QueuePositionOf& position) {
    QueueChoice choice{&mission};
    if (!move_only(mission)) return choice;
    QueuePosition best;
    for (const auto* peer : active) {
        if ((mission.state != "QUEUED" && peer->state == "QUEUED") || !same_move_queue(mission, step, *peer))
            continue;
        if (!choice.contested && position) best = position(mission, step);
        choice.contested = true;
        const auto candidate = position ? position(*peer, *current_stop(*peer)) : QueuePosition{};
        if (before(*peer, *choice.first, candidate, best)) {
            choice.first = peer;
            best = candidate;
        }
    }
    return choice;
}

bool can_assign_move(const Mission& mission, std::span<Mission* const> active) {
    if (!simple_move(mission)) return true;
    // Сначала закрепляем робота за старшей заявкой. Как только он назначен,
    // остальные могут получить роботов и готовить свободные подъезды.
    return std::ranges::none_of(active, [&](const Mission* peer) {
        return peer->state == "QUEUED" && simple_move(*peer) && same_move_queue(mission, 0, *peer) &&
            before(*peer, mission);
    });
}

bool final_approach(const Graph& graph, const traffic::GrantWindow& window,
                    std::span<const std::string> tail) {
    if (tail.size() < 2) return false;
    bool past_entry = false;
    for (const auto& id : tail.subspan(1)) {
        const auto node = graph.find_node(id);
        if (!node) return false;
        // Соседние перекрёстки идут одним блоком. Следующий отдельный перекрёсток
        // означает, что от этой остановки ещё предстоит проехать другой подъезд.
        if (window.is_junction(*node)) {
            if (past_entry) return false;
        } else {
            past_entry = true;
        }
    }
    return true;
}

bool rolling_entry(const Graph& graph, const traffic::GrantWindow& window,
                   EntryPath lead, std::span<const EntryPath> peers,
                   const std::function<bool(std::string_view)>& free) {
    // От State осталось одно выданное ребро A–P. Дальше нужен весь
    // проезд P–X–...–Q до первой точки за блоком перекрёстков.
    if (!lead.driving || lead.released != 2 || peers.empty() || lead.nodes.size() < 4 ||
        lead.nodes.size() - 2 > traffic::GrantWindow::intersection_lookahead) return false;
    const auto path = lead.nodes.subspan(1);
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto node = graph.find_node(path[i]);
        const bool inside = i > 0 && i + 1 < path.size();
        if (!node || window.is_junction(*node) != inside ||
            std::ranges::contains(lead.nodes.first(i + 1), path[i])) return false;
    }

    for (const auto& peer : peers) {
        const auto route = peer.nodes;
        // Сосед уже получил въезд, подошёл или едет по последнему ребру
        // к своему подходу. Оставляем обычную очередь по времени прибытия.
        if (!peer.released || peer.released >= route.size() || route.back() != path.back() ||
            final_approach(graph, window, route) ||
            (peer.released > 1 && final_approach(graph, window, route.subspan(1)))) return false;

        // Совпадать может только непрерывный конец маршрута в horizon.
        auto prefix = route.size();
        for (auto i = path.size(); i && prefix && path[i - 1] == route[prefix - 1]; --i) --prefix;
        if (prefix < peer.released) return false;
        for (const auto& id : route.first(prefix))
            if (!graph.find_node(id) || std::ranges::contains(path, id)) return false;
    }
    // Остальные заявки проверяем только после проверки всей очереди к цели.
    return std::ranges::all_of(path, free);
}

bool already_served(const Mission& waiting, std::size_t step, const Visit* visit,
                    std::span<Mission* const> active) {
    if (!visit || visit->map != waiting.map_id || visit->node != waiting.steps.at(step).node_id) return false;
    if (waiting.created_at_ms <= visit->completed_at) return true;
    // Заявка могла прийти позже, пока у точки ещё оставалась прежняя очередь.
    return std::ranges::any_of(active, [&](const Mission* peer) {
        const auto peer_step = current_stop(*peer);
        return peer_step && peer->map_id == visit->map && peer->steps[*peer_step].node_id == visit->node &&
            peer->created_at_ms <= visit->completed_at;
    });
}

std::string_view pickup_load(const MissionStep& step) {
    std::string_view load;
    for (const auto& action : step.actions) {
        if (field(action, "actionType") != "pick") continue;
        if (!load.empty() || load_id(action).empty()) return {};
        load = load_id(action);
    }
    return load;
}

const std::string& drop_source(const MissionStep& step) {
    return step.after_drop_mission_id.empty() ? step.inferred_drop_mission_id : step.after_drop_mission_id;
}

bool supplies(const Mission& source, const Mission& pickup, std::size_t step, bool completed) {
    const auto& target = pickup.steps.at(step);
    const auto load = pickup_load(target);
    if (load.empty() || source.id == pickup.id || source.map_id != pickup.map_id) return false;
    for (std::size_t i = 0; i < source.steps.size(); ++i) {
        const auto& candidate = source.steps[i];
        if (candidate.node_id != target.node_id || std::ranges::none_of(candidate.actions, [&](const auto& action) {
                return field(action, "actionType") == "drop" && load_id(action) == load;
            })) continue;
        if (!completed) return true;
        // COMPLETED относится к шагу конкретной миссии. Проверяем также
        // успешный drop из принятого dispatch состояния этой попытки.
        if (i < source.step_states.size() && source.step_states[i].state == "COMPLETED" &&
            std::ranges::any_of(source.step_states[i].actions, [](const auto& action) {
                return field(action, "actionType") == "drop" && field(action, "status") == "FINISHED";
            })) return true;
    }
    return false;
}

bool load_fits(const Mission& mission, const fms::v1::RobotStatus& robot) {
    std::vector<std::string_view> carried;
    for (const auto& load : robot.loads()) carried.push_back(load.load_id());
    const auto capacity = robot.has_load_slots() ? robot.load_slots() : 1u;
    // Прогоняем заявленные операции по порядку. Выгрузка второго шага
    // может использовать груз, который этот же робот заберёт на первом.
    for (const auto& step : mission.steps) {
        for (const auto& action : step.actions) {
            const auto type = field(action, "actionType");
            if (type == "pick") {
                if (carried.size() >= capacity) return false;
                carried.push_back(load_id(action));
            } else if (type == "drop") {
                const auto load = load_id(action);
                const auto found = load.empty() ? carried.begin() : std::ranges::find(carried, load);
                if (found == carried.end()) return false;
                carried.erase(found);
            }
        }
    }
    return true;
}

bool approach_cleared(const traffic::GrantWindow& window, std::span<const std::uint32_t> arrivals,
                      std::optional<std::uint32_t> actual, std::span<const std::uint32_t> held) {
    const auto entrance = [&](std::uint32_t node) {
        return std::ranges::any_of(arrivals, [&](auto at) {
            return at == node || window.single_access(at) == node;
        });
    };
    // При выезде из кармана робот может уже подтвердить следующий узел,
    // пока старое разрешение ещё защищает въезд в этот карман.
    return (!actual || !entrance(*actual)) && std::ranges::none_of(held, entrance);
}

std::vector<std::uint32_t> remaining_arrival_nodes(const Graph& graph, std::span<Mission* const> active,
                                                  std::string_view departing_robot) {
    std::vector<std::uint32_t> goals;
    for (const auto* mission : active) {
        if (mission->map_id != graph.map_id || mission->finished() ||
            (!departing_robot.empty() && mission->robot_id == departing_robot)) continue;
        // У ожидающей назначения миссии текущий шаг ещё не установлен.
        const auto first = static_cast<std::size_t>(mission->current_step.value_or(0));
        if (first >= mission->steps.size()) continue;
        // При отмене робот ещё может двигаться к цели текущего шага.
        const auto end = mission->state == "CANCELING" ? first + 1 : mission->steps.size();
        for (auto step = first; step < end; ++step) {
            const auto goal = graph.find_node(mission->steps[step].node_id);
            if (!goal) continue;
            const auto arrivals = graph.arrival_nodes(*goal);
            goals.insert(goals.end(), arrivals.begin(), arrivals.end());
        }
    }
    return goals;
}

std::optional<routing::Route> departure(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::span<const std::uint32_t> occupied, std::span<const std::uint32_t> goals,
    std::span<const traffic::ParkingContinuation> continuations, std::span<const std::uint32_t> parked,
    const routing::Router::AllowEdge& clear, const std::function<bool(std::uint32_t)>& can_park,
    std::size_t search_limit, bool allow_corridor) {
    const std::unordered_set<std::uint32_t> blocked(occupied.begin(), occupied.end());
    const std::unordered_set<std::uint32_t> requested(goals.begin(), goals.end());
    const auto access = window.single_access(from);
    std::vector<std::uint32_t> destinations;
    for (std::uint32_t node = 0; node < graph.nodes.size(); ++node) {
        if (node != from && node != access && !blocked.contains(node) && !requested.contains(node) &&
            !window.is_junction(node) && (allow_corridor || !window.inside_corridor(node)) &&
            (!can_park || can_park(node))) destinations.push_back(node);
    }
    const auto free_edge = [&](std::uint32_t edge, std::uint32_t to) {
        return !blocked.contains(to) && (!clear || clear(edge, to));
    };
    // Только для ближайшего кандидата проверяем, что стоянка не закрывает проезд.
    while (!destinations.empty()) {
        auto path = router.route(from, destinations, free_edge, search_limit);
        if (!path) return {};
        const auto end = path->nodes.back();
        // Для выезда берём текущие резервы, для проверки стоянки — места, где
        // роботы могут остаться. Начало действующей base соседа не убирает его путь из проверки.
        if (!traffic::parking_blocks_exit(router, end, parked, continuations)) return path;
        std::erase(destinations, end);
    }
    return {};
}

std::optional<traffic::ServiceVisit> service_visit(const Graph& graph, std::uint32_t point,
    const Mission& guest, std::uint32_t attempt, const traffic::ProtectedRoute& base,
    std::span<const std::vector<std::string>> routes) {
    const auto step = current_stop(guest);
    if (!step || guest.state != "RUNNING" || !guest.current_step || guest.robot_id.empty() ||
        guest.map_id != graph.map_id || guest.robot_id != base.robot || base.map != graph.map_id ||
        base.version != graph.version || base.reached >= base.nodes.size() || point >= graph.nodes.size() ||
        base.key != std::format("{}/{}/s{}", guest.id, attempt, *step) ||
        *step >= routes.size() || routes[*step].empty() || routes[*step].back() != graph.nodes[point].id) return {};

    // При нескольких въездах на станцию нужен именно выбранный физический узел.
    // Без плана следующего шага можно оценить только подъезд.
    const auto next = *step + 1;
    traffic::ServiceVisit visit{guest.robot_id, base.nodes.back(), {}};
    if (next < guest.steps.size() && next < routes.size() && !routes[next].empty() &&
        routes[next].front() == graph.nodes[point].id) visit.next = graph.find_node(routes[next].back());
    return visit;
}

std::optional<routing::Route> departure_with_traffic(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::string_view robot, const DepartureTraffic& traffic_state,
    std::optional<traffic::ProjectedStop> waiting, const NearbyExit* nearby) {
    auto occupants = traffic_state.occupants;
    auto continuations = traffic_state.continuations;
    std::vector<traffic::TrafficOccupant> projected_occupants;
    std::vector<traffic::ParkingContinuation> projected_continuations;
    if (waiting) {
        if (waiting->robot == robot || waiting->node == from || waiting->node >= graph.nodes.size()) return {};
        projected_occupants.assign(occupants.begin(), occupants.end());
        const auto follower = std::ranges::find(projected_occupants, waiting->robot, &traffic::TrafficOccupant::robot);
        if (follower == projected_occupants.end() || follower->map != graph.map_id) return {};
        // Здесь подъезд уже закончен. Старую позу и старую base этого
        // робота убираем только из снимка для проверки будущего выезда.
        follower->node = graph.nodes[waiting->node].id;
        follower->pose.reset();
        follower->stationary = true;
        occupants = projected_occupants;

        projected_continuations.assign(continuations.begin(), continuations.end());
        for (auto& continuation : projected_continuations) {
            if (continuation.robot == waiting->robot) continuation.from = waiting->node;
        }
        continuations = projected_continuations;
    }
    std::vector<std::uint32_t> occupied, parked;
    for (const auto& other : occupants) {
        if (other.robot == robot || other.map != graph.map_id) continue;
        if (const auto node = graph.find_node(other.node)) {
            occupied.push_back(*node);
            if ((other.stationary && !other.has_mission) || (waiting && other.robot == waiting->robot))
                parked.push_back(*node);
        }
    }
    std::vector<const traffic::ProtectedRoute*> issued;
    const traffic::ProtectedRoute* approach = nullptr;
    for (const auto& [id, base] : traffic_state.held) {
        if (id == robot || base.map != graph.map_id) continue;
        if (base.version != graph.version || base.reached >= base.nodes.size()) return {};
        if (waiting && id == waiting->robot) {
            approach = &base;
            continue;
        }
        const auto live = std::span(base.nodes).subspan(base.reached);
        occupied.insert(occupied.end(), live.begin(), live.end());
        issued.push_back(&base);
        if (base.terminal_parking) parked.push_back(base.nodes.back());
    }
    std::optional<routing::Route> regular;
    // При повторной проверке конкретной стоянки другой выезд не подходит.
    if (!nearby || !nearby->destination) {
        const traffic::PointPassage geometry(graph, occupants, issued);
        if (geometry.unknown_geometry()) return {};
        regular = departure(graph, router, window, from, occupied, traffic_state.goals,
            continuations, parked, [&](auto edge, auto to) { return geometry.clear(robot, edge, to); });
    }
    if (!nearby || (waiting && !approach)) return regular;

    // В расчёте выезда второй уже доехал. Защищаем его остановку до
    // окончания манёвра первого. Действующие base в traffic_state не меняем.
    std::vector<traffic::ProtectedRoute> others;
    others.reserve(issued.size() + (approach ? 1 : 0));
    for (const auto* base : issued) others.push_back(*base);
    if (approach)
        others.push_back({approach->robot, approach->key, graph.map_id, graph.version,
                          {waiting->node}, {}, 0, true});
    const traffic::TransitSnapshot snapshot{occupants, others, traffic_state.goals, continuations, nearby->passages};
    auto near = traffic::near_point_departure(graph, router, window, snapshot,
                                              std::string(robot), from, nearby->destination);
    auto nearest = near && (!regular || near->seconds < regular->seconds) ? std::move(near) : std::move(regular);
    if (!nearest || !nearby->visit || nearby->destination || waiting) return nearest;
    // Собственную base пропускали при проверке соседей. Если владельцу
    // уже выдали задание, начинать новый служебный переезд нельзя.
    if (traffic_state.held.contains(std::string(robot))) return {};
    auto choice = traffic::choose_service_parking(graph, router, window, snapshot, std::string(robot),
                                                   *nearby->visit, std::move(*nearest));
    if (choice.selected.action == traffic::ParkingCost::Action::NoExit) return {};
    return std::move(choice.route);
}

bool approach_keeps_exit(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::string_view robot, const DepartureTraffic& state,
    traffic::ProjectedStop waiting, const NearbyExit* nearby,
    const std::function<traffic::DetourObservation(const traffic::ProtectedRoute&)>& observe) {
    if (from >= graph.nodes.size() || waiting.node >= graph.nodes.size() ||
        waiting.node == from || waiting.robot == robot) return false;
    if (departure_with_traffic(graph, router, window, from, robot, state, waiting, nearby)) return true;

    // Только для занятой точки с одним выездом. Очередь или резерв будущего
    // прибытия не подтверждают, что первый робот уже остановился здесь.
    if (!nearby || nearby->destination || !observe) return false;
    const auto access = window.single_access(from);
    if (!access || waiting.node == *access) return false;
    const auto owner = state.held.find(std::string(robot));
    if (owner == state.held.end() || owner->second.map != graph.map_id ||
        owner->second.version != graph.version || owner->second.nodes.empty() ||
        owner->second.reached != owner->second.nodes.size() - 1 || owner->second.nodes.back() != from)
        return false;

    // Если единственный выезд занят чужой base, он закрыт и без подъезда.
    // Сдвигаем только одного робота и только за последнее посещение выезда.
    const traffic::ProtectedRoute* transit = nullptr;
    std::size_t next = 0;
    for (const auto& [id, base] : state.held) {
        if (id == robot || id == waiting.robot || base.map != graph.map_id) continue;
        if (base.version != graph.version || base.reached >= base.nodes.size() ||
            base.edges.size() + 1 != base.nodes.size()) return false;
        const auto live = std::span(base.nodes).subspan(base.reached);
        if (std::ranges::contains(live, waiting.node)) return false;
        const auto last = std::ranges::find_last(live, *access);
        if (last.empty()) continue;
        if (transit || id != base.robot || base.nodes.back() == *access) return false;
        transit = &base;
        next = base.nodes.size() - last.size() + 1;
    }
    if (!transit || transit->nodes[next] >= graph.nodes.size() ||
        transit->nodes[transit->reached] >= graph.nodes.size()) return false;
    const auto motion = observe(*transit);
    if (!motion.fresh || !motion.moving_order || motion.moving_order->map_version != graph.version ||
        motion.confirmed_exit_edges < next - transit->reached ||
        motion.confirmed_exit_edges > transit->edges.size() - transit->reached) return false;

    // Не убираем оставшуюся base, другие резервы, заявки и габариты.
    auto held = state.held;
    auto& tail = held.at(transit->robot);
    std::vector<traffic::TrafficOccupant> fleet(state.occupants.begin(), state.occupants.end());
    const auto moving = std::ranges::find(fleet, transit->robot, &traffic::TrafficOccupant::robot);
    if (moving == fleet.end() || moving->map != graph.map_id || moving->stationary || !moving->has_mission ||
        moving->node != graph.nodes[tail.nodes[tail.reached]].id) return false;
    tail.nodes.erase(tail.nodes.begin(), tail.nodes.begin() + next);
    tail.edges.erase(tail.edges.begin(), tail.edges.begin() + next);
    tail.reached = 0;
    moving->node = graph.nodes[tail.nodes.front()].id;
    moving->pose.reset();
    return departure_with_traffic(graph, router, window, from, robot,
        {fleet, held, state.goals, state.continuations}, waiting, nearby).has_value();
}

namespace {
// Проверяем корпус у старта. В прогнозе пропускаем только подтверждённые
// рёбра одного соседа. Остальные заявки сохраняем, включая замены horizon.
bool waiting_space(const Graph& graph, const traffic::ProtectedRoute& path,
                   const std::vector<traffic::TrafficOccupant>& fleet,
                   std::span<const traffic::TransitPassage> passages,
                   const traffic::ProtectedRoute& lead, std::size_t count,
                   std::unordered_set<std::uint32_t>& claimed) {
    auto bodies = fleet;
    for (auto& o : bodies) {
        if (o.robot == path.robot) continue;
        o.node.clear();
        o.pose.reset();
    }
    const traffic::PointPassage body(graph, bodies, {}, traffic::ProjectedStop{path.robot, path.nodes.front()});
    if (body.unknown_geometry()) return false;
    auto leaving = std::span(lead.edges).subspan(lead.reached, count);
    for (const auto& [owner, edge] : passages) {
        if (edge >= graph.edges.size() || body.edge_blocker(owner, edge) ||
            graph.edges[edge].from == path.nodes.front() || graph.edges[edge].to == path.nodes.front()) return false;
        if (owner == lead.robot && !leaving.empty()) {
            if (edge != leaving.front()) return false;
            leaving = leaving.subspan(1);
            continue;
        }
        claimed.insert(graph.edges[edge].from);
        claimed.insert(graph.edges[edge].to);
    }
    return leaving.empty();
}

// Проверяем только возможность принять задание на месте. Этот снимок
// не попадает в реестр резервов и не даёт разрешения на движение.
bool can_start_here(const Mission& job, const Graph& graph, routing::Router& router,
                    const traffic::ProtectedRoute& path, const DepartureTraffic& state,
                    const traffic::ServiceDepartureLimits& limits, const OnSiteWait& wait) {
    using namespace traffic;
    const auto start = path.nodes.front();
    if (!wait.observe || limits.window.is_junction(start) ||
        limits.window.single_access(start) == path.nodes.back() ||
        parking_blocks_exit(router, start, limits.parked, state.continuations)) return false;

    // Учитываем и другие станции с тем же физическим местом подъезда.
    std::vector<Mission*> peers;
    for (auto* other : wait.active)
        if (other->id != job.id) peers.push_back(other);
    if (std::ranges::contains(remaining_arrival_nodes(graph, peers, {}), start)) return false;

    std::vector<TrafficOccupant> fleet(state.occupants.begin(), state.occupants.end());
    const auto me = std::ranges::find(fleet, path.robot, &TrafficOccupant::robot);
    if (me == fleet.end() || me->map != graph.map_id || me->node != graph.nodes[start].id ||
        !me->stationary || me->has_mission) return false;
    std::vector<ProtectedRoute> bases;
    bases.reserve(state.held.size() + 1);
    for (const auto& [id, r] : state.held) {
        if (r.map != graph.map_id) continue;
        if (id == path.robot || r.robot != id || r.version != graph.version ||
            r.nodes.size() != r.edges.size() + 1 || r.reached >= r.nodes.size() ||
            std::ranges::any_of(r.nodes, [&](auto v) { return v >= graph.nodes.size(); }) ||
            std::ranges::any_of(r.edges, [&](auto e) { return e >= graph.edges.size(); })) return false;
        bases.push_back(r);
    }
    bases.push_back({path.robot, path.key, path.map, path.version, {start}, {}, 0});
    const auto check = [&] {
        return FixedRouteGate{}.plan_extension(graph, fleet, bases, path, [](auto) { return false; });
    };
    const auto blocked = check();
    if (blocked.granted || !blocked.free_nodes || blocked.free_nodes >= path.nodes.size()) return false;
    const auto lead = std::ranges::find(bases, blocked.blocking_robot, &ProtectedRoute::robot);
    if (lead == bases.end() || lead->robot == path.robot) return false;
    const auto moving = std::ranges::find(fleet, lead->robot, &TrafficOccupant::robot);
    if (moving == fleet.end() || moving->map != graph.map_id || moving->stationary || !moving->has_mission ||
        moving->node != graph.nodes[lead->nodes[lead->reached]].id) return false;

    // В State сосед подтвердил выезд за последнее посещение занятого узла.
    const auto motion = wait.observe(*lead);
    const auto live = std::span(lead->nodes).subspan(lead->reached);
    if (!motion.fresh || !motion.moving_order || motion.moving_order->map_version != graph.version ||
        motion.confirmed_exit_edges >= live.size() || std::ranges::contains(live, start)) return false;
    const auto shared = std::ranges::find_last(live, path.nodes[blocked.free_nodes]);
    if (shared.empty()) return false;
    const auto count = live.size() - shared.size() + 1;
    if (count > motion.confirmed_exit_edges) return false;

    std::unordered_set<std::uint32_t> claimed;
    if (!waiting_space(graph, path, fleet, wait.passages, *lead, count, claimed)) return false;

    // Сдвигаем только копию одного участника. Все остальные остаются
    // на месте. Для первого участка применяем штатную проверку выезда.
    const auto next = lead->reached + count;
    moving->node = graph.nodes[lead->nodes[next]].id;
    moving->pose.reset();
    lead->nodes.erase(lead->nodes.begin(), lead->nodes.begin() + next);
    lead->edges.erase(lead->edges.begin(), lead->edges.begin() + next);
    lead->reached = 0;
    const auto after = check();
    if (after.granted) return after.released_nodes == path.nodes.size();
    const ServiceDepartureLimits projected{limits.window, limits.parked, state.continuations,
        [&](auto v) { return !claimed.contains(v) && !std::ranges::contains(state.goals, v); }};
    return preview_departure(graph, router, path, fleet, bases, projected, after.free_nodes).has_value();
}
} // namespace

std::optional<routing::Route> follow_up_route(
    const Mission& mission, const Graph& graph, routing::Router& router,
    const traffic::GrantWindow& window, std::uint32_t from, const std::string& robot,
    const DepartureTraffic& traffic_state, const std::function<bool(std::uint32_t)>& can_wait,
    const OnSiteWait* wait) {
    if (mission.map_id != graph.map_id || mission.steps.size() < 2 || !move_only(mission) ||
        (!mission.requested_robot_id.empty() && mission.requested_robot_id != robot) ||
        std::ranges::any_of(mission.steps, [](const auto& step) { return !drop_source(step).empty(); })) return {};

    const auto first = graph.find_node(mission.steps.front().node_id);
    const auto next = graph.find_node(mission.steps[1].node_id);
    if (!first || !next || !std::ranges::contains(graph.arrival_nodes(*first), from)) return {};
    const auto targets = graph.arrival_nodes(*next);
    if (std::ranges::contains(targets, from)) return {};
    const auto nominal = router.route(from, targets);
    if (!nominal) return {};

    const auto access = window.single_access(from);
    const auto checked_departure = [&](const routing::Route& route, bool detour,
                                       const traffic::ServiceDepartureLimits* limits = nullptr) {
        const traffic::ProtectedRoute proposed{robot, mission.id + "/local-departure",
            graph.map_id, graph.version, route.nodes, route.edges, 0};
        return traffic::service_departure_route(graph, router, proposed, access,
            traffic_state.occupants, traffic_state.held, detour, limits);
    };
    // Учитываем и подтверждённые стоянки, и уже разрешённые конечные точки.
    std::vector<std::uint32_t> parked;
    if (can_wait) {
        for (const auto& o : traffic_state.occupants) {
            if (o.map != graph.map_id || o.robot == robot || !o.stationary || o.has_mission) continue;
            if (auto v = graph.find_node(o.node)) parked.push_back(*v);
        }
        for (const auto& [id, r] : traffic_state.held)
            if (id != robot && r.map == graph.map_id && r.terminal_parking && !r.nodes.empty())
                parked.push_back(r.nodes.back());
    }
    const traffic::ServiceDepartureLimits limits{window, parked, traffic_state.continuations,
        [&](auto v) { return !std::ranges::contains(traffic_state.goals, v) && can_wait(v); }};
    // Проверка может найти выезд по другой ветке. Сравниваем направленные рёбра.
    const auto matches = [](const routing::Route& path, const routing::Route& safe) {
        return !safe.edges.empty() && safe.edges.size() <= path.edges.size() &&
               std::equal(safe.edges.begin(), safe.edges.end(), path.edges.begin());
    };
    if (auto safe = checked_departure(*nominal, true, can_wait ? &limits : nullptr)) {
        // Полностью свободный путь к цели, включая готовый объезд.
        if (safe->nodes.back() == nominal->nodes.back()) return safe;
        // Можно освободить въезд и подождать по пути. Цель шага сохраняем.
        // Границу base отдельно проверит MissionRunner перед выдачей.
        if (matches(*nominal, *safe)) return nominal;
    }

    // Пока сосед проезжает, можно принять миссию с первым шагом на месте.
    if (wait && can_wait && can_wait(from) && can_start_here(mission, graph, router,
            {robot, mission.id + "/local-departure", graph.map_id, graph.version,
             nominal->nodes, nominal->edges}, traffic_state, limits, *wait)) return nominal;

    // На коротком пути ждать негде. Ищем выезд через свободную точку.
    auto departure = departure_with_traffic(graph, router, window, from, robot, traffic_state);
    if (!departure || !checked_departure(*departure, false)) return {};
    const auto remaining = router.route(departure->nodes.back(), targets,
        [&](std::uint32_t, std::uint32_t to) { return to != from && to != access; });
    if (!remaining) return {};

    // Если более ранняя остановка перекроет выезд, оставляем карман.
    if (auto path = can_wait ? without_pocket(router, *departure, *remaining) : std::nullopt) {
        auto safe = checked_departure(*path, true, &limits);
        if (safe && matches(*path, *safe)) return path;
    }

    departure->nodes.insert(departure->nodes.end(), std::next(remaining->nodes.begin()), remaining->nodes.end());
    departure->edges.insert(departure->edges.end(), remaining->edges.begin(), remaining->edges.end());
    departure->seconds += remaining->seconds;
    return departure;
}

} // namespace work_point
