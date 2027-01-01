#include "missions/MoveObservation.hpp"
#include "fleet/Availability.hpp"

#include <limits>
#include <cmath>

bool stopped_on_node(const fms::v1::RobotStatus& status, const Graph& graph, const std::string& node) {
    if (status.pose().map_id() != graph.map_id || status.last_node_id() != node) return false;
    const auto index = graph.find_node(node);
    if (!index) return false;
    const auto& point = graph.nodes[*index];
    return stopped_at(status, {point.x, point.y, point.theta});
}

namespace traffic {

bool MoveObservation::matches() const {
    // Только подтверждённая ревизия того же шага. Одинакового lastNodeId мало.
    return age_ms >= 0 && age_ms <= DetourTiming::state_interval && state.robot_id() == base.robot &&
        state.localized() && state.has_pose() && state.pose().map_id() == graph.map_id &&
        base.map == graph.map_id && base.version == graph.version &&
        base.reached < base.nodes.size() && base.nodes[base.reached] < graph.nodes.size() &&
        base.nodes.size() == base.edges.size() + 1 && base.nodes.size() == progress.released_nodes() &&
        base.reached == progress.last_node_index() && graph.nodes[base.nodes[base.reached]].id == progress.last_node_id() &&
        progress.revision() == progress.confirmed_revision() && progress.update_rejected().empty() &&
        recovery_assessment::matches_move(state, mission, step, progress);
}

std::optional<MoveRevision> MoveObservation::revision(std::uint64_t epoch, std::size_t grants) const {
    if (!matches() || progress.revision() == std::numeric_limits<std::uint32_t>::max()) return {};
    if (base.reached == base.edges.size()) {
        if (!progress.waiting_for_release() || !stopped_on_node(state, graph, progress.last_node_id())) return {};
    } else if (!state.driving() || progress.waiting_for_release()) return {};
    return MoveRevision{base.robot, base.map, base.key, graph.version, progress.revision(),
                        epoch, base.nodes.size(), base.reached, grants};
}

std::optional<Renewal> MoveObservation::renewal(const TimedDetourPlanner& planner) const {
    if (base.reached >= base.edges.size() || progress.waiting_for_release() || !state.driving() || !matches())
        return {};
    const auto edges = std::span(base.edges).subspan(base.reached);
    const bool requested = progress.base_requested();
    if (!requested) {
        const auto report = motion(planner.forecast, DetourTiming::limits.max_sample_age);
        if (report.progress) {
            const auto time = planner.grant_window.remaining_time(edges, *report.progress);
            if (time <= GrantWindow::renew_before) return Renewal{time, false};
        }
    }
    // Для штатного State без свежего прогноза сохраняем прежний предел.
    const auto time = planner.grant_window.state_renewal_time(edges, requested);
    if (!time) return {};
    return Renewal{*time, !requested};
}

bool near_base_end(const Graph& graph, const ProtectedRoute& base, const fms::v1::RobotStatus& state) {
    if (!state.has_pose() || state.pose().map_id() != graph.map_id || base.nodes.size() < 2 ||
        base.nodes.back() >= graph.nodes.size() || base.nodes[base.nodes.size() - 2] >= graph.nodes.size())
        return false;
    const auto& from = graph.nodes[base.nodes[base.nodes.size() - 2]];
    const auto& end = graph.nodes[base.nodes.back()];
    const auto& pose = state.pose();
    const auto distance = std::hypot(pose.x() - end.x, pose.y() - end.y);
    // Поза уточняет причину остановки. До нового lastNodeId ребро защищено.
    return distance <= kOnNodeTolerance && distance < std::hypot(pose.x() - from.x, pose.y() - from.y);
}

bool at_last_edge_end(const Graph& graph, const ProtectedRoute& base, const fms::v1::RobotStatus& state) {
    return base.nodes.size() >= 2 && base.reached == base.nodes.size() - 2 && near_base_end(graph, base, state);
}

DetourObservation MoveObservation::motion(const TrafficForecast& forecast, Time max_age_ms) const {
    // При выезде State может опередить поток миссий на один узел.
    // Это свидетельство прибытия. Проверку для новой выдачи оставляем более строгой.
    if (max_age_ms < 0 || age_ms < 0 || age_ms > DetourTiming::state_interval || base.map != graph.map_id ||
        base.version != graph.version || base.reached >= base.nodes.size() ||
        base.edges.size() + 1 != base.nodes.size() || !state.has_pose() || !state.localized() ||
        state.pose().map_id() != graph.map_id || state.robot_id() != base.robot) return {};
    const auto sequence = state.observed_order().node_sequence();
    const auto reached = sequence / 2;
    const auto revision = progress.confirmed_revision();
    if (!progress.update_rejected().empty() ||
        progress.released_nodes() > base.nodes.size() || progress.released_nodes() <= reached ||
        sequence % 2 != 0 || reached < base.reached || base.nodes[reached] >= graph.nodes.size() ||
        state.last_node_id() != graph.nodes[base.nodes[reached]].id ||
        !recovery_assessment::matches_order(state, mission, step, revision)) return {};

    const bool at_reported_node = reached == base.reached && progress.last_node_index() == reached &&
        progress.last_node_id() == state.last_node_id();
    // matches_order уже проверил паузу, безопасность и ошибки робота.
    const bool stopped = age_ms <= DetourTiming::max_state_review && !state.driving();
    const bool on_node = stopped && stopped_on_node(state, graph, progress.last_node_id());
    // Ещё один локальный резерв может уже появиться. Для прибытия
    // достаточно State с последней подтверждённой ревизией.
    if (at_reported_node && progress.waiting_for_release() && on_node)
        return {.boundary_state_ms = sample_ms};
    if (progress.revision() != revision) return {};
    if (progress.released_nodes() == reached + 1) {
        // Робот может сразу прислать конечный узел без отдельного State
        // об остановке на ребре. В control ещё удерживается последний проезд.
        if (reached == base.reached + 1 && reached + 1 == base.nodes.size() &&
            stopped && stopped_on_node(state, graph, state.last_node_id())) {
            return {.confirmed_exit_edges = 1,
                    .arrival = DetourObservation::Arrival{sample_ms, {graph.version, revision}}};
        }
        return {};
    }

    DetourObservation observation{};
    if (state.driving() && !state.paused()) {
        observation.fresh = age_ms <= max_age_ms;
        observation.moving_order = DetourOrder{graph.version, revision};
    }
    // Учитываем только подтверждённую часть base. Свежий state может
    // подтвердить выезд ещё до того, как робот начнёт движение.
    if (!at_reported_node || progress.waiting_for_release()) return observation;
    if (state.driving() || age_ms <= DetourTiming::limits.max_sample_age)
        observation.confirmed_exit_edges = progress.released_nodes() - reached - 1;
    if (observation.confirmed_exit_edges && on_node) observation.departure_state_ms = sample_ms;
    if (observation.confirmed_exit_edges == 1 && stopped && at_last_edge_end(graph, base, state))
        observation.arrival = DetourObservation::Arrival{sample_ms, {graph.version, revision}};
    if (!observation.fresh) return observation;

    // Новый прогноз требует подтверждённого движения по текущему заказу.
    const auto& pose = state.pose();
    const auto observed_at = max_age_ms - age_ms;
    observation.progress = forecast.progress_at(
        graph, std::span(base.edges).first(base.reached + 1), base.reached,
        {observed_at, pose.x(), pose.y(), pose.theta()}, kOnNodeTolerance);
    if (observation.progress) {
        // Локально зарезервированный хвост может быть длиннее подтверждённого base.
        observation.progress->confirmed_edges = observation.confirmed_exit_edges;
    }
    return observation;
}

} // namespace traffic
