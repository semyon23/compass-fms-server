#include "missions/grants/ReservedExit.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "traffic/TrafficSnapshot.hpp"

#include <utility>

namespace traffic {
namespace {
bool same_exit(const Graph& graph, const ProtectedRoute& exit, const ExtensionCommand& command,
               const std::string& mission, std::size_t step) {
    const auto& request = command.request();
    const auto& tail = request.replace_tail();
    if (command.state() == ExtensionCommand::State::Blocked || !request.has_replace_tail() ||
        request.mission_id() != mission || request.move_node_id() != "s" + std::to_string(step) ||
        request.released_nodes() != exit.nodes.size() || tail.from_index() != 0 ||
        exit.nodes.size() != exit.edges.size() + 1 ||
        std::cmp_less(tail.edges_size(), exit.edges.size()) || tail.nodes_size() != tail.edges_size()) return false;
    for (std::size_t i = 0; i < exit.edges.size(); ++i) {
        if (tail.nodes(i).node_id() != graph.nodes.at(exit.nodes[i + 1]).id ||
            tail.edges(i).edge_id() != graph.edges.at(exit.edges[i]).id) return false;
    }
    return true;
}
} // namespace

ExitStatus exit_status(const Graph& graph, const ProtectedRoute& exit, const std::string& mission,
                       std::size_t step, const fms::v1::MoveProgress& move, const fms::v1::RobotStatus& state,
                       const ExtensionCommand* pending, GrantTime now, std::int64_t now_ms) {
    if (exit.map != graph.map_id || exit.version != graph.version || exit.robot != state.robot_id() ||
        exit.reached >= exit.nodes.size() || exit.reached != move.last_node_index() ||
        move.last_node_id() != graph.nodes.at(exit.nodes[exit.reached]).id ||
        !move.update_rejected().empty() || !TrafficSnapshot::fresh_state_time(state, now_ms) ||
        (pending && !same_exit(graph, exit, *pending, mission, step))) return ExitStatus::Unknown;
    const bool matches = recovery_assessment::matches_reservation(state, mission, step, move);

    // После State подтверждённая команда может ещё находиться в очереди отправки.
    if (!pending || pending->state() == ExtensionCommand::State::Confirmed) {
        if (!matches || !move.revision() || move.confirmed_revision() != move.revision() ||
            move.released_nodes() != exit.nodes.size() ||
            (pending && pending->request().revision() != move.revision())) return ExitStatus::Unknown;
        return ExitStatus::Confirmed;
    }

    // До установки нового пути план может ещё содержать предыдущую ревизию.
    // Повторная отправка и новый проход не сдвигают срок исходной команды.
    const auto queued = pending->queued_at();
    const auto revision = pending->request().revision();
    if (!queued || now < *queued || now - *queued >= std::chrono::milliseconds(DetourTiming::max_exit_wait) ||
        revision <= move.confirmed_revision() || revision - move.confirmed_revision() != 1 ||
        move.revision() > revision || move.revision() < move.confirmed_revision()) return ExitStatus::Unknown;
    // State может опередить статус шага. Сохраняем только очередь и только
    // при той же позиции. Новую ревизию это подтверждением не делает.
    if (!matches && !(exit.reached == 0 && state.observed_order().node_sequence() == 0 &&
        state.last_node_id() == move.last_node_id() &&
        recovery_assessment::matches_order(state, mission, step, revision))) return ExitStatus::Unknown;
    return ExitStatus::AwaitingState;
}
} // namespace traffic
