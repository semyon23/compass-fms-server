#pragma once

#include "traffic/DecisionRecord.hpp"
#include <catch2/catch_test_macros.hpp>

namespace traffic::replay {

inline Graph read_map(const json& header) {
    REQUIRE(header.at("schema").get<int>() == 1);
    Graph g;
    header.at("map").get_to(g.map_id);
    header.at("version").get_to(g.version);
    for (const auto& n : header.at("nodes")) {
        GraphNode node;
        n.at(0).get_to(node.id);
        n.at(1).get_to(node.x);
        n.at(2).get_to(node.y);
        g.node_index.emplace(node.id, g.nodes.size());
        g.nodes.push_back(std::move(node));
    }
    for (const auto& v : header.at("edges")) {
        GraphEdge e;
        v.at(0).get_to(e.id);
        v.at(1).get_to(e.from);
        v.at(2).get_to(e.to);
        REQUIRE(e.from < g.nodes.size());
        REQUIRE(e.to < g.nodes.size());
        v.at(3).get_to(e.length);
        v.at(4).get_to(e.cost);
        if (!v.at(5).is_null()) e.max_speed = v.at(5).get<double>();
        g.edge_index.emplace(e.id, g.edges.size());
        g.edges.push_back(std::move(e));
    }
    return g;
}

inline DetourObservation read_motion(const json& frame, const ProtectedRoute& peer) {
    const auto& o = frame.at("observations").at(peer.robot);
    DetourObservation value{o.at("fresh").get<bool>(), std::nullopt};
    if (!o.at("progress").is_null()) value.progress = o.at("progress").get<ForecastProgress>();
    if (o.contains("moving_order")) value.moving_order = o.at("moving_order").get<DetourOrder>();
    value.confirmed_exit_edges = o.value("confirmed_exit_edges", std::size_t{0});
    if (o.contains("departure_state_ms")) value.departure_state_ms = o.at("departure_state_ms").get<Time>();
    if (o.contains("boundary_state_ms")) value.boundary_state_ms = o.at("boundary_state_ms").get<Time>();
    if (const auto arrival = o.find("arrival"); arrival != o.end()) {
        value.arrival = DetourObservation::Arrival{arrival->at("state_at_ms").get<Time>(),
                                                   arrival->at("order").get<DetourOrder>()};
    }
    return value;
}

// Проверяем первоначальный допуск, наложение предложения и весь новый префикс.
inline void replay_continuation(const Graph& graph, std::span<const TrafficOccupant> fleet,
        std::span<const ProtectedRoute> held, const ProtectedRoute& base, const ProtectedRoute& plan,
        const json& row, Clock::time_point tick, GateResult& gate) {
    using A = RouteContinuation::Action;
    REQUIRE(gate_record(gate,tick) == row.at("before"));
    REQUIRE(gate.free_nodes == row.at("free_nodes"));
    RouteContinuation choice;
    for (auto action : {A::Follow,A::Approach,A::WaitForExit,A::WaitForBoundary,A::ReplaceTail,A::TurnToStop})
        if (row.at("action") == action_name(action)) choice.action = action;
    REQUIRE(choice.action != A::Recheck);
    row.at("edges").get_to(choice.edges);
    row.at("waiting_for").get_to(choice.waiting_for);
    if (gate.detour && row.contains("passage")) choice.offered_edges = gate.detour->edges;
    if (const auto p=row.find("path"); p!=row.end()) {
        auto& path = choice.shortcut.emplace();
        p->at("edges").get_to(path.edges);
        p->at("nodes").get_to(path.nodes);
        p->at("seconds").get_to(path.seconds);
        REQUIRE(path.edges.size()+1 == path.nodes.size());
        for (std::size_t i=0; i<path.edges.size(); ++i) {
            const auto& e = graph.edges.at(path.edges[i]);
            REQUIRE(e.from == path.nodes[i]);
            REQUIRE(e.to == path.nodes[i+1]);
        }
    }
    REQUIRE(apply_continuation(choice,base,plan,gate));
    if (!gate.granted) return;
    auto prefix = base;
    const auto offset = gate.detour ? 0 : base.edges.size();
    const auto& edges = gate.detour ? gate.detour->edges : plan.edges;
    for (const auto edge : std::span(edges).subspan(offset,choice.edges)) {
        prefix.edges.push_back(edge);
        prefix.nodes.push_back(graph.edges.at(edge).to);
    }
    prefix.terminal_parking = plan.terminal_parking && prefix.nodes.back() == plan.nodes.back();
    REQUIRE(prefix.nodes.size() == gate.released_nodes);
    REQUIRE(FixedRouteGate{}.check(graph,fleet,held,prefix).granted);
}
} // namespace traffic::replay
