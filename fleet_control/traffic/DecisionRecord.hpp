#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/RouteReview.hpp"
#include <nlohmann/json.hpp>

namespace traffic {

// Индексы в ProtectedRoute и Route относятся ровно к графу из заголовка журнала.
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ProtectedRoute, robot, key, map, version, nodes, edges, reached, terminal_parking)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ObservedTrafficPose, x, y, order, sequence)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ForecastProgress, observed_at, remaining_fraction, incoming_remaining, confirmed_edges)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DetourOrder, map_version, revision)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(OpposingQueue::Passage, key, reached, edges)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(OpposingQueue, boundary, members, delay)

inline void to_json(nlohmann::json& out, const TrafficOccupant& robot) {
    out = {{"robot", robot.robot}, {"map", robot.map}, {"node", robot.node},
           {"stationary", robot.stationary}, {"has_mission", robot.has_mission}};
    out["radius"] = robot.radius ? nlohmann::json(*robot.radius) : nlohmann::json(nullptr);
    if (robot.pose) out["pose"] = *robot.pose;
}

inline void from_json(const nlohmann::json& in, TrafficOccupant& robot) {
    in.at("robot").get_to(robot.robot);
    in.at("map").get_to(robot.map);
    in.at("node").get_to(robot.node);
    in.at("stationary").get_to(robot.stationary);
    in.at("has_mission").get_to(robot.has_mission);
    // У старых записей действовала модель робота-точки.
    const auto radius = in.find("radius");
    robot.radius = radius == in.end() ? std::optional{0.0} :
        radius->is_null() ? std::nullopt : std::optional{radius->get<double>()};
    robot.pose.reset();
    if (const auto pose = in.find("pose"); pose != in.end()) robot.pose = pose->get<ObservedTrafficPose>();
}

namespace replay {
using nlohmann::json;
using Clock = std::chrono::steady_clock;

// В пределах одного шага State подтвердил A → B → A.
// Дальнейший путь и причину возврата здесь не оцениваем.
inline std::optional<std::uint32_t> confirmed_return_via(const ProtectedRoute& base) {
    const auto i = base.reached;
    if (i < 2 || i >= base.nodes.size() || i > base.edges.size()) return std::nullopt;
    if (base.nodes[i - 2] != base.nodes[i] || base.nodes[i - 1] == base.nodes[i])
        return std::nullopt;
    return base.nodes[i - 1];
}

inline json map_record(const Graph& graph, double speed) {
    auto nodes = json::array();
    auto edges = json::array();
    for (const auto& n : graph.nodes) nodes.push_back({n.id, n.x, n.y});
    for (const auto& e : graph.edges)
        edges.push_back({e.id, e.from, e.to, e.length, e.cost, e.max_speed ? json(*e.max_speed) : json(nullptr)});
    return {{"schema", 1}, {"map", graph.map_id}, {"version", graph.version},
            {"speed", speed}, {"nodes", std::move(nodes)}, {"edges", std::move(edges)}};
}

inline json observation(const DetourObservation& o) {
    json record{{"fresh", o.fresh}, {"progress", o.progress ? json(*o.progress) : json(nullptr)}};
    if (o.moving_order) record["moving_order"] = *o.moving_order;
    if (o.confirmed_exit_edges) record["confirmed_exit_edges"] = o.confirmed_exit_edges;
    if (o.departure_state_ms) record["departure_state_ms"] = *o.departure_state_ms;
    if (o.boundary_state_ms) record["boundary_state_ms"] = *o.boundary_state_ms;
    if (o.arrival) record["arrival"] = {{"state_at_ms", o.arrival->state_at_ms}, {"order", o.arrival->order}};
    return record;
}

inline json wait_record(const DetourWait* w, Clock::time_point tick) {
    if (!w) return nullptr;
    // Округление вверх сохраняет даже последнюю долю миллисекунды до дедлайна.
    const auto left = std::chrono::ceil<std::chrono::milliseconds>(w->until - tick);
    json record{{"route", w->route_key}, {"blocker", w->blocker}, {"base", w->blocker_key},
                {"reached", w->blocker_reached}, {"left_ms", left.count()}, {"reason", w->reason}};
    if (w->blocker_order) record["blocker_order"] = *w->blocker_order;
    if (!w->timed_path.empty()) record["timed_path"] = w->timed_path;
    if (w->confirmed_exit) record["confirmed_exit"] = true;
    if (w->queue) record["queue"] = *w->queue;
    if (w->queue && w->parallel_exit) record["parallel_exit"] = true;
    if (w->fork_exit) record["fork_exit"] = true;
    if (w->continuation_deadline) {
        record["continuation_left_ms"] =
            std::chrono::ceil<std::chrono::milliseconds>(*w->continuation_deadline - tick).count();
    }
    if (w->review) {
        const auto review_left = std::chrono::ceil<std::chrono::milliseconds>(w->review->until - tick);
        record["review"] = {{"state_at_ms", w->review->state_at_ms}, {"left_ms", review_left.count()}};
        if (w->review->awaiting_extension) record["review"]["awaiting_extension"] = true;
        if (w->review->awaiting_arrival) record["review"]["awaiting_arrival"] = true;
        if (w->review->awaiting_step_start) record["review"]["awaiting_step_start"] = true;
    }
    return record;
}

inline json gate_record(const GateResult& r, Clock::time_point tick) {
    json path = nullptr;
    if (r.detour) path = {{"nodes", r.detour->nodes}, {"edges", r.detour->edges}, {"seconds", r.detour->seconds}};
    return {{"granted", r.granted}, {"nodes", r.released_nodes}, {"reason", r.reason},
            {"blocker", r.blocking_robot}, {"detour", path}, {"wait", wait_record(r.wait ? &*r.wait : nullptr, tick)}};
}

// Сохраняем отдельно результат проверки резервов и предложение планировщика.
// Это позволяет воспроизвести ограничение base и причину ожидания.
inline json continuation_record(const RouteContinuation& choice, const GateResult& original,
                                bool applied, Clock::time_point tick) {
    json record{{"action", action_name(choice.action)}, {"edges", choice.edges},
                {"waiting_for", choice.waiting_for}, {"applied", applied}};
    if (applied) {
        record["before"] = gate_record(original, tick);
        record["free_nodes"] = original.free_nodes;
    }
    if (choice.passage) {
        const auto& group = *choice.passage;
        auto& comparison = record["passage"];
        comparison["selected"] = group.selected ? json(*group.selected) : json(nullptr);
        comparison["options"] = json::array();
        for (const auto& option : group.options)
            comparison["options"].push_back({{"result", passage_result_name(option.result)},
                {"metres", option.metres}, {"clear", option.clear}, {"edges", option.edges},
                {"blocker", option.blocker}, {"delayed", option.delayed},
                {"release_ms", option.release ? json(*option.release) : json(nullptr)}});
    }
    if (choice.shortcut) {
        const auto& via = *choice.shortcut;
        record["path"] = {{"nodes", via.nodes}, {"edges", via.edges}, {"seconds", via.seconds}};
    }
    for (const auto& cost : choice.scores) {
        if (!cost) record["scores"].push_back(nullptr);
        else record["scores"].push_back({{"drive_ms", cost->drive}, {"wait_ms", cost->wait},
            {"penalty_ms", cost->penalty}, {"usable", cost->usable}});
    }
    return record;
}
} // namespace replay
} // namespace traffic
