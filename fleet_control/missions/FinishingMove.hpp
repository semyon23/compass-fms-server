#pragma once

#include "missions/Mission.hpp"
#include "missions/RecoveryAssessment.hpp"

#include <algorithm>
#include <cstdint>
#include <span>

namespace assignment {

// Только для оценки. Узел назначения не становится свободным по таймеру.
inline bool finishing_move(const Mission& m, const Graph& graph, const traffic::ProtectedRoute& base,
                           const fms::v1::MoveProgress& progress, const fms::v1::RobotStatus& state,
                           std::int64_t age_ms) {
    if (m.state != "RUNNING" || !m.current_step || *m.current_step < 0 || m.error ||
        m.robot_id != state.robot_id() ||
        base.robot != m.robot_id || m.map_id != graph.map_id || base.map != graph.map_id ||
        base.version != graph.version || !base.terminal_parking ||
        age_ms < 0 || age_ms > traffic::DetourTiming::state_interval ||
        !state.driving() || !state.localized() || !state.has_pose() ||
        state.pose().map_id() != graph.map_id || !state.errors().empty()) return false;
    const auto step = static_cast<std::size_t>(*m.current_step);
    if (step + 1 != m.steps.size() || !m.steps[step].actions.empty() ||
        base.edges.size() + 1 != base.nodes.size() || base.reached >= base.edges.size()) return false;
    // Уступка тоже заканчивается освобождением робота. Учитываем только
    // его собственный отвод от указанной точки на последнем ребре.
    if (!m.yield_from.empty() || m.transit_yield) {
        if (m.yield_from.empty() || step != 0 || m.requested_robot_id != m.robot_id ||
            graph.find_node(m.yield_from) != base.nodes.front() ||
            base.edges.size() - base.reached != 1) return false;
    }
    const auto goal = graph.find_node(m.steps[step].node_id);
    if (!goal || !std::ranges::contains(graph.arrival_nodes(*goal), base.nodes.back())) return false;
    // Проверяем весь путь от последнего подтверждённого узла до финиша.
    if (base.nodes[base.reached] >= graph.nodes.size()) return false;
    for (auto i = base.reached; i < base.edges.size(); ++i) {
        if (base.edges[i] >= graph.edges.size() || base.nodes[i + 1] >= graph.nodes.size()) return false;
        const auto& edge = graph.edges[base.edges[i]];
        if (edge.from != base.nodes[i] || edge.to != base.nodes[i + 1]) return false;
    }
    return graph.nodes[base.nodes[base.reached]].id == progress.last_node_id() &&
        progress.last_node_index() == base.reached && progress.total_nodes() == base.nodes.size() &&
        progress.released_nodes() == progress.total_nodes() && !progress.waiting_for_release() &&
        progress.update_rejected().empty() && progress.revision() == progress.confirmed_revision() &&
        recovery_assessment::matches_move(state, m.id, step, progress);
}

// После проверки finishing_move считаем и текущее ребро целиком.
inline double remaining_seconds(const traffic::ProtectedRoute& base, const routing::Router& router) {
    return router.path_seconds(std::span(base.edges).subspan(base.reached));
}
} // namespace assignment
