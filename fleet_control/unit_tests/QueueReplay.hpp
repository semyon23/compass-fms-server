#pragma once

#include "traffic/DecisionRecord.hpp"
#include "traffic/HorizonWait.hpp"
#include <catch2/catch_test_macros.hpp>

namespace traffic::replay {

// Поток миссии и State могут прийти в разных проходах. Не берём
// будущее сообщение робота для решения, которое FMS уже приняла.
class RobotProgress {
public:
    void observe(const json& event) {
        if (event.value("type", "") == "robot") latest_[event.at("robot").get<std::string>()] = event;
    }

    bool matches(const json& frame) const {
        const auto& route = frame.at("wanted");
        const auto it = latest_.find(route.at("robot").get<std::string>());
        // В старых архивах сохранены только traffic-replay.
        if (it == latest_.end()) return true;
        const auto& state = it->second;
        const auto order =
            frame.at("mission").get<std::string>() + "-s" + std::to_string(frame.at("step").get<unsigned>());
        if (state.at("order") != order || state.at("update") != frame.at("revision")) return true;
        return state.at("sequence") == 2 * route.at("reached").get<std::size_t>();
    }

private:
    std::map<std::string, json> latest_;
};

// Отдельно воспроизводим допуск ожидания. Обычная проверка can_wait
// должна сохранить запрет въезда на эту точку.
inline bool horizon_wait(const Graph& graph, const GrantWindow& window,
                         std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> held,
                         const ProtectedRoute& here, const json& frame, const GateResult& gate) {
    const auto row = frame.find("queue_horizon");
    if (row == frame.end() || !row->at("allowed").get<bool>()) return false;
    REQUIRE(gate.detour);
    const auto count = row->at("exit_edges").get<std::size_t>();
    REQUIRE(count == frame.at("window_edges"));
    const auto path = row->at("peer").get<ProtectedRoute>();
    TrafficPassages claims;
    for (const auto& base : held) {
        if (base.map != graph.map_id || base.version != graph.version) continue;
        for (auto i = base.reached; i < base.nodes.size(); ++i)
            claims.add(base.map, graph.nodes.at(base.nodes[i]).id, base.robot,
                       TrafficPassages::Part::Retained);
        if (base.robot != path.robot) continue;
        for (auto i = base.nodes.size(); i < path.nodes.size(); ++i) {
            TrafficPassages::Direction direction{};
            if (i && i + 1 < path.nodes.size())
                direction = {graph.nodes.at(path.nodes[i - 1]).id, graph.nodes.at(path.nodes[i + 1]).id};
            claims.add(path.map, graph.nodes.at(path.nodes[i]).id, path.robot,
                       TrafficPassages::Part::UnreleasedTail, direction);
        }
    }
    DetourObservation motion;
    motion.moving_order = DetourOrder{graph.version, row->at("revision")};
    motion.confirmed_exit_edges = row->at("confirmed_edges");
    const HorizonWait stop{graph, window, claims, fleet, held, here};
    return stop.check(path, motion, *gate.detour, count) == HorizonWait::Result::Clear;
}
} // namespace traffic::replay
