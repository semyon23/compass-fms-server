#pragma once

#include "missions/Mission.hpp"
#include "missions/RecoveryAssessment.hpp"

#include <algorithm>
#include <cstdint>

namespace assignment {

// Только для оценки. Узел назначения не становится свободным по таймеру.
inline bool finishing_move(const Mission& m, const Graph& graph, const traffic::ProtectedRoute& base,
                           const fms::v1::MoveProgress& progress, const fms::v1::RobotStatus& state,
                           std::int64_t age_ms) {
    if (m.state != "RUNNING" || !m.current_step || *m.current_step < 0 || m.error ||
        !m.yield_from.empty() || m.transit_yield || m.robot_id != state.robot_id() ||
        base.robot != m.robot_id || m.map_id != graph.map_id || base.map != graph.map_id ||
        base.version != graph.version || !base.terminal_parking ||
        age_ms < 0 || age_ms > traffic::DetourTiming::state_interval ||
        !state.driving() || !state.localized() || !state.has_pose() ||
        state.pose().map_id() != graph.map_id || !state.errors().empty()) return false;
    const auto step = static_cast<std::size_t>(*m.current_step);
    if (step + 1 != m.steps.size() || base.nodes.empty()) return false;
    const auto goal = graph.find_node(m.steps[step].node_id);
    if (!goal || !std::ranges::contains(graph.arrival_nodes(*goal), base.nodes.back())) return false;
    return m.steps[step].actions.empty() &&
        base.nodes.size() >= 2 && base.reached == base.nodes.size() - 2 &&
        base.edges.size() + 1 == base.nodes.size() && base.nodes.back() < graph.nodes.size() &&
        base.nodes[base.reached] < graph.nodes.size() &&
        base.edges.back() < graph.edges.size() &&
        graph.edges[base.edges.back()].from == base.nodes[base.reached] &&
        graph.edges[base.edges.back()].to == base.nodes.back() &&
        graph.nodes[base.nodes[base.reached]].id == progress.last_node_id() &&
        progress.last_node_index() == base.reached && progress.total_nodes() == base.nodes.size() &&
        progress.released_nodes() == progress.total_nodes() && !progress.waiting_for_release() &&
        progress.update_rejected().empty() && progress.revision() == progress.confirmed_revision() &&
        recovery_assessment::matches_move(state, m.id, step, progress);
}
} // namespace assignment
